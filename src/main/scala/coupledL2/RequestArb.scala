/** *************************************************************************************
 * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2020-2021 Peng Cheng Laboratory
 *
 * XiangShan is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 * http://license.coscl.org.cn/MulanPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 *
 * See the Mulan PSL v2 for more details.
 * *************************************************************************************
 */

package xscache.coupledL2

import chisel3._
import chisel3.util._
import utility._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLMessages._
import org.chipsalliance.cde.config.Parameters
import xscache.coupledL2._
import xscache.chi.HasCHIOpcodes

/*
 * SteerS2ToS3 carries local pipeline steering metadata from RequestArb s2 to MainPipe s3.
 * Each bit records that s2 has issued a non-blocking read to one task data source.
 */
class SteerS2ToS3 extends Bundle {
  val refillBufRead  = Bool()
  val releaseBufRead = Bool()
  val putBufRead     = Bool()
  val sinkCDataRead  = Bool()
  val partialMerge  = Bool()

  def assertOH: Unit = {
    val issuedVec = Seq(refillBufRead || releaseBufRead, putBufRead, sinkCDataRead)
    assert(Mux(partialMerge,
      putBufRead && (refillBufRead ^ releaseBufRead) && !sinkCDataRead,
      PopCount(VecInit(issuedVec)) <= 1.U),
      "Only an owned partial merge may read both original and replacement bytes")
  }
}

class RequestArb(implicit p: Parameters) extends L2Module
  with HasCHIOpcodes {

  require(beatSize == 2)

  val io = IO(new Bundle() {
    /* receive incoming tasks */
    val sinkA    = Flipped(DecoupledIO(new TaskBundle))
    val ATag     = Input(UInt(tagBits.W)) // !TODO: very dirty, consider optimize structure
    val ASet     = Input(UInt(setBits.W)) // To pass A entrance status to MP for blockA-info of ReqBuf
    val s1Entrance = ValidIO(new L2Bundle {
      val set = UInt(setBits.W)
    })

    val sinkB    = Flipped(DecoupledIO(new TaskBundle))
    val sinkC    = Flipped(DecoupledIO(new TaskBundle))
    val mshrTask = Flipped(DecoupledIO(new TaskBundle))

    /* read/write directory */
    val dirRead_s1 = DecoupledIO(new DirRead())  // To directory, read meta/tag

    /* send task to mainpipe */
    val taskToPipe_s2 = ValidIO(new TaskBundle())
    /* send s1 task info to mainpipe to help hint */
    val mshrHintQInfo = ValidIO(new TaskBundle)
    val sinkCHintQInfo = ValidIO(new TaskBundle)
    /* send s2 steer signals to mainpipe s3 */
    val steerToPipe_s2 = Output(new SteerS2ToS3)

    /* send mshrBuf read request */
    val refillBufRead_s2 = ValidIO(new MSHRBufRead)
    val releaseBufRead_s2 = ValidIO(new MSHRBufRead)
    /* send channel task dataBuf read request */
    val putBufRead_s2 = ValidIO(new PutBufRead)

    /* status of each pipeline stage */
    val status_s1 = Output(new PipeEntranceStatus) // set & tag of entrance status
    val status_vec = Vec(2, ValidIO(new PipeStatus))
    val status_vec_toTX = Vec(2, ValidIO(new PipeStatusWithCHI))

    /* handle set conflict, capacity conflict */
    val fromMSHRCtl = Input(new BlockInfo())
    val fromMainPipe = Input(new BlockInfo())
    val fromGrantBuffer = Input(new Bundle() {
      val blockSinkReqEntrance = new BlockInfo()
      val blockMSHRReqEntrance = Bool()
    })
    val fromTXDAT = Input(new TXDATBlockBundle)
    val fromTXRSP = Input(new TXRSPBlockBundle)
    val fromTXREQ = Input(new TXBlockBundle)

    /* MSHR Status */
    val msInfo = Vec(mshrsAll, Flipped(ValidIO(new MSHRInfo())))
  })

  /* ======== Reset ======== */
  val resetFinish = RegInit(false.B)
  val resetIdx = RegInit((cacheParams.sets - 1).U)
  /* block reqs when reset */
  when(!resetFinish) {
    resetIdx := resetIdx - 1.U
  }
  when(resetIdx === 0.U) {
    resetFinish := true.B
  }

  val s0_fire   = Wire(Bool())
  val s1_fire   = Wire(Bool())
  val s1_cango  = Wire(Bool())
  val s2_ready  = Wire(Bool())
  val mshr_task_s1 = RegInit(0.U.asTypeOf(Valid(new TaskBundle())))

  val s1_needs_replRead = mshr_task_s1.valid && mshr_task_s1.bits.fromA && mshr_task_s1.bits.replTask && (
    mshr_task_s1.bits.opcode === Grant         ||
    mshr_task_s1.bits.opcode === GrantData     ||
    mshr_task_s1.bits.opcode === AccessAckData ||
    mshr_task_s1.bits.opcode === AccessAck     || // For MSHR Task caused by Put.
    mshr_task_s1.bits.opcode === HintAck
  )

  assert(!s1_needs_replRead || mshr_task_s1.bits.opcode =/= GrantData || mshr_task_s1.bits.dsWen, 
    "replTask of GrantData with no DataStorage write was not expected")

  assert(!s1_needs_replRead || mshr_task_s1.bits.opcode =/= AccessAckData || mshr_task_s1.bits.dsWen,
    "replTask of AccessAckData with no DataStorage write was not expected")

  assert(!s1_needs_replRead || mshr_task_s1.bits.opcode =/= HintAck || mshr_task_s1.bits.dsWen,
    "replTask of HintAck with no DataStorage write was not expected")

  /* ======== Stage 0 ======== */
  // if mshr_task_s1 is replRead, it might stall and wait for dirRead.ready, so we block new mshrTask from entering
  // TODO: will cause msTask path vacant for one-cycle after replRead, since not use Flow so as to avoid ready propagation
  io.mshrTask.ready := !io.fromGrantBuffer.blockMSHRReqEntrance && !s1_needs_replRead && !(mshr_task_s1.valid && !s2_ready) &&
    !io.fromTXDAT.blockMSHRReqEntrance &&
    !io.fromTXRSP.blockMSHRReqEntrance &&
    !io.fromTXREQ.blockMSHRReqEntrance
  
    s0_fire := io.mshrTask.valid && io.mshrTask.ready

  /* ======== Stage 1 ======== */
  /* latch mshr_task from s0 to s1 */
  val mshr_replRead_stall = mshr_task_s1.valid && s1_needs_replRead && (!io.dirRead_s1.ready || io.fromMainPipe.blockG_s1)
  mshr_task_s1.valid := mshr_task_s1.valid && !s1_fire || s0_fire

  when (s0_fire) {
    mshr_task_s1.bits := io.mshrTask.bits
  }


  /* Channel interaction from s1 */
  val A_task = io.sinkA.bits
  val B_task = io.sinkB.bits
  val C_task = io.sinkC.bits
  val block_A = io.fromMSHRCtl.blockA_s1 || io.fromMainPipe.blockA_s1 || io.fromGrantBuffer.blockSinkReqEntrance.blockA_s1
  val block_B = io.fromMSHRCtl.blockB_s1 || io.fromMainPipe.blockB_s1 || io.fromGrantBuffer.blockSinkReqEntrance.blockB_s1 ||
    io.fromTXDAT.blockSinkBReqEntrance ||
    io.fromTXRSP.blockSinkBReqEntrance
  val block_C = io.fromMSHRCtl.blockC_s1 || io.fromMainPipe.blockC_s1 || io.fromGrantBuffer.blockSinkReqEntrance.blockC_s1

//  val noFreeWay = Wire(Bool())

  val sinkValids = VecInit(Seq(
    io.sinkC.valid && !block_C,
    io.sinkB.valid && !block_B,
    io.sinkA.valid && !block_A
  )).asUInt

  // TODO: A Hint is allowed to enter if !s2_ready for mcp2_stall

  val sink_ready_basic = io.dirRead_s1.ready && resetFinish && !mshr_task_s1.valid && s2_ready

  io.sinkA.ready := sink_ready_basic && !block_A && !sinkValids(1) && !sinkValids(0) // SinkC prior to SinkA & SinkB
  io.sinkB.ready := sink_ready_basic && !block_B && !sinkValids(0) // SinkB prior to SinkA
  io.sinkC.ready := sink_ready_basic && !block_C

  val chnl_task_s1 = Wire(Valid(new TaskBundle()))
  chnl_task_s1.valid := io.dirRead_s1.ready && sinkValids.orR && resetFinish
  chnl_task_s1.bits := ParallelPriorityMux(sinkValids, Seq(C_task, B_task, A_task))

  // mshr_task_s1 is s1_[reg]
  // task_s1 is [wire] to s2_reg
  val task_s1 = Mux(mshr_task_s1.valid, mshr_task_s1, chnl_task_s1)
  val s1_to_s2_valid = task_s1.valid && !mshr_replRead_stall

  s1_cango  := task_s1.valid && !mshr_replRead_stall
  s1_fire   := s1_cango && s2_ready

  io.mshrHintQInfo.valid := mshr_task_s1.valid && !mshr_replRead_stall && s2_ready &&
    !mshr_task_s1.bits.partialRepl
  io.mshrHintQInfo.bits := mshr_task_s1.bits
  io.sinkCHintQInfo.valid := io.sinkC.fire
  io.sinkCHintQInfo.bits := io.sinkC.bits

  /* Meta read request */
  // ^ only sinkA/B/C tasks need to read directory
  io.dirRead_s1.valid := s2_ready && (chnl_task_s1.valid && !mshr_task_s1.valid || s1_needs_replRead && !io.fromMainPipe.blockG_s1)
  io.dirRead_s1.bits.set := task_s1.bits.set
  io.dirRead_s1.bits.tag := task_s1.bits.tag
  // invalid way which causes mshr_retry
  // TODO: random waymask can be used to avoid multi-way conflict
  io.dirRead_s1.bits.wayMask := Mux(mshr_task_s1.valid && mshr_task_s1.bits.mshrRetry, (~(1.U(cacheParams.ways.W) << mshr_task_s1.bits.way)), Fill(cacheParams.ways, "b1".U))
  io.dirRead_s1.bits.replacerInfo.opcode := task_s1.bits.opcode
  io.dirRead_s1.bits.replacerInfo.channel := task_s1.bits.channel
  io.dirRead_s1.bits.replacerInfo.reqSource := task_s1.bits.reqSource
  io.dirRead_s1.bits.replacerInfo.refill_prefetch := s1_needs_replRead && (mshr_task_s1.bits.opcode === HintAck && mshr_task_s1.bits.dsWen)
  io.dirRead_s1.bits.refill := s1_needs_replRead
  io.dirRead_s1.bits.mshrId := task_s1.bits.mshrId
  io.dirRead_s1.bits.cmoAll := A_task.cmoAll
  io.dirRead_s1.bits.cmoWay := A_task.way

  // block same-set A req
  io.s1Entrance.valid := mshr_task_s1.valid && s2_ready && mshr_task_s1.bits.metaWen || io.sinkC.fire || io.sinkB.fire
  io.s1Entrance.bits.set  := Mux(
    mshr_task_s1.valid && mshr_task_s1.bits.metaWen,
    mshr_task_s1.bits.set,
    Mux(io.sinkC.fire, C_task.set, B_task.set)
  )

  /* ========  Stage 2 ======== */
  val s1_AHint_fire = io.sinkA.fire && io.sinkA.bits.opcode === Hint
  // any req except AHint might access DS, and continuous DS accesses are prohibited
  val ds_mcp2_stall = if(enableMCP2) RegNext(s1_fire && !s1_AHint_fire) else false.B

  s2_ready  := !ds_mcp2_stall

  val task_s2 = RegInit(0.U.asTypeOf(task_s1))
  task_s2.valid := s1_fire
  when(s1_fire) { task_s2.bits := task_s1.bits }

/*  val sameSet_s2 = task_s2.valid && task_s2.bits.fromA && !task_s2.bits.mshrTask && task_s2.bits.set === A_task.set
  val sameSet_s3 = RegNext(task_s2.valid && task_s2.bits.fromA && !task_s2.bits.mshrTask) &&
    RegEnable(task_s2.bits.set, task_s2.valid) === A_task.set
  val sameSetCnt = PopCount(VecInit(io.msInfo.map(s => s.valid && s.bits.set === A_task.set && s.bits.fromA) :+
    sameSet_s2 :+ sameSet_s3).asUInt)
  noFreeWay := sameSetCnt >= cacheParams.ways.U
 */
  io.taskToPipe_s2 := task_s2

  // MSHR task
  val mshrTask_s2 = task_s2.valid && task_s2.bits.mshrTask
  val mshrTask_s2_a_upwards = task_s2.bits.fromA &&
    ( task_s2.bits.opcode === GrantData     ||
      task_s2.bits.opcode === Grant         && task_s2.bits.dsWen ||
      task_s2.bits.opcode === AccessAck     || // for mshr grant task caused by put
      task_s2.bits.opcode === AccessAckData ||
      task_s2.bits.opcode === HintAck       && task_s2.bits.dsWen)
  // For GrantData, read refillBuffer
  // Caution: GrantData-alias may read DataStorage or ReleaseBuf instead
  // Release-replTask also read refillBuf and then write to DS
  val releaseRefillData = task_s2.bits.replTask && (
    task_s2.bits.toTXREQ && (
      task_s2.bits.chiOpcode.get === WriteBackFull ||
      task_s2.bits.chiOpcode.get === WriteEvictFull ||
      afterIssueEbOrElse(task_s2.bits.chiOpcode.get === WriteEvictOrEvict, false.B) ||
      task_s2.bits.chiOpcode.get === Evict
    )
  )
  io.refillBufRead_s2.valid := mshrTask_s2 && (
    releaseRefillData ||
    mshrTask_s2_a_upwards && !task_s2.bits.useProbeData)
  io.refillBufRead_s2.bits.id := task_s2.bits.mshrId

  // ReleaseData and ProbeAckData read releaseBuffer
  // channel is used to differentiate GrantData and ProbeAckData
  val snoopNeedData = task_s2.bits.fromB && task_s2.bits.toTXDAT && isSnpRespDataX(task_s2.bits.chiOpcode.get)
  val releaseNeedData = task_s2.bits.toTXDAT && task_s2.bits.chiOpcode.get === CopyBackWrData
  val dctNeedData = task_s2.bits.toTXDAT && task_s2.bits.chiOpcode.get === CompData
  val cmoNeedData = task_s2.bits.toTXREQ && task_s2.bits.cmoTask && (
    task_s2.bits.chiOpcode.get === WriteCleanFull ||
    task_s2.bits.chiOpcode.get === WriteBackFull
  )
  val snpHitReleaseNeedData = !mshrTask_s2 && task_s2.bits.fromB && task_s2.bits.snpHitReleaseWithData
  io.releaseBufRead_s2.valid := task_s2.valid && Mux(
    mshrTask_s2,
    task_s2.bits.readProbeDataDown || mshrTask_s2_a_upwards && task_s2.bits.useProbeData,
    snpHitReleaseNeedData
  )
  io.releaseBufRead_s2.bits.id := Mux(
    task_s2.bits.snpHitRelease,
    task_s2.bits.snpHitReleaseIdx,
    task_s2.bits.mshrId
  )

  /* putBuffer read request generation */
  val partialMerge_s2 = task_s2.bits.mshrTask && task_s2.bits.fromA &&
    task_s2.bits.opcode === AccessAck && task_s2.bits.putPartial
  io.putBufRead_s2.valid := task_s2.valid && task_s2.bits.fromA &&
    (!task_s2.bits.mshrTask && task_s2.bits.opcode === PutFullData || partialMerge_s2)
  io.putBufRead_s2.bits.id := task_s2.bits.bufIdx
  io.putBufRead_s2.bits.consume := !partialMerge_s2

  /* s2 steer signals to s3 */
  private val steer_s2 = RegInit(0.U.asTypeOf(io.steerToPipe_s2))
  steer_s2.refillBufRead := io.refillBufRead_s2.valid
  steer_s2.releaseBufRead := io.releaseBufRead_s2.valid
  steer_s2.putBufRead := io.putBufRead_s2.valid
  steer_s2.sinkCDataRead := false.B
  steer_s2.partialMerge := task_s2.valid && partialMerge_s2

  io.steerToPipe_s2 := steer_s2

  /* status of each pipeline stage */
  io.status_s1.sets := VecInit(Seq(C_task.set, B_task.set, io.ASet, mshr_task_s1.bits.set))
  io.status_s1.tags := VecInit(Seq(C_task.tag, B_task.tag, io.ATag, mshr_task_s1.bits.tag))
 // io.status_s1.isKeyword := VecInit(Seq(C_task.isKeyword, B_task.isKeyword, io.isKeyword, mshr_task_s1.bits.isKeyword))

  require(io.status_vec.size == 2)
  io.status_vec.zip(Seq(task_s1, task_s2)).foreach {
    case (status, task) =>
      status.valid := task.valid
      status.bits.channel := task.bits.channel
  }

  require(io.status_vec_toTX.size == 2)
  io.status_vec_toTX.zip(Seq(task_s1, task_s2)).foreach {
    case (status, task) =>
      status.valid := task.valid
      status.bits.channel := task.bits.channel
      status.bits.txChannel := task.bits.txChannel
      status.bits.mshrTask := task.bits.mshrTask
  }

  dontTouch(io)

  io.steerToPipe_s2.assertOH

  // Performance counters
  XSPerfAccumulate("mshr_req", s0_fire)
  XSPerfAccumulate("mshr_req_stall", io.mshrTask.valid && !io.mshrTask.ready)

  XSPerfAccumulate("sinkA_req", io.sinkA.fire)
  XSPerfAccumulate("sinkB_req", io.sinkB.fire)
  XSPerfAccumulate("sinkC_req", io.sinkC.fire)

  XSPerfAccumulate("sinkA_stall", io.sinkA.valid && !io.sinkA.ready)
  XSPerfAccumulate("sinkB_stall", io.sinkB.valid && !io.sinkB.ready)
  XSPerfAccumulate("sinkC_stall", io.sinkC.valid && !io.sinkC.ready)

  XSPerfAccumulate("sinkA_stall_by_mshrFull", io.sinkA.valid && io.fromMSHRCtl.blockA_s1)
  XSPerfAccumulate("sinkB_stall_by_mshrFull", io.sinkB.valid && io.fromMSHRCtl.blockB_s1)

  XSPerfAccumulate("sinkA_stall_by_mainpipe_conflict",
    io.sinkA.valid && !io.fromMSHRCtl.blockA_s1 && io.fromMainPipe.blockA_s1)
  XSPerfAccumulate("sinkB_stall_by_mainpipe_conflict",
    io.sinkB.valid && !io.fromMSHRCtl.blockB_s1 && io.fromMainPipe.blockB_s1)
  XSPerfAccumulate("sinkC_stall_by_mainpipe_conflict",
    io.sinkC.valid && !io.fromMSHRCtl.blockC_s1 && io.fromMainPipe.blockC_s1)
  
  XSPerfAccumulate("sinkA_stall_by_grantBuf",
    io.sinkA.valid && !io.fromMSHRCtl.blockA_s1 && !io.fromMainPipe.blockA_s1 &&
    io.fromGrantBuffer.blockSinkReqEntrance.blockA_s1)
  XSPerfAccumulate("sinkB_stall_by_grantBuf",
    io.sinkB.valid && !io.fromMSHRCtl.blockB_s1 && !io.fromMainPipe.blockB_s1 &&
    io.fromGrantBuffer.blockSinkReqEntrance.blockB_s1)
  XSPerfAccumulate("sinkC_stall_by_grantBuf",
    io.sinkC.valid && !io.fromMSHRCtl.blockC_s1 && !io.fromMainPipe.blockC_s1 &&
    io.fromGrantBuffer.blockSinkReqEntrance.blockC_s1)
  
  XSPerfAccumulate("sinkB_stall_by_TXDAT",
    io.sinkB.valid && !io.fromMSHRCtl.blockB_s1 && !io.fromMainPipe.blockB_s1 &&
    !io.fromGrantBuffer.blockSinkReqEntrance.blockB_s1 &&
    io.fromTXDAT.blockSinkBReqEntrance)
  XSPerfAccumulate("sinkB_stall_by_TXRSP",
    io.sinkB.valid && !io.fromMSHRCtl.blockB_s1 && !io.fromMainPipe.blockB_s1 &&
    !io.fromGrantBuffer.blockSinkReqEntrance.blockB_s1 &&
    !io.fromTXDAT.blockSinkBReqEntrance &&
    io.fromTXRSP.blockSinkBReqEntrance)

  XSPerfAccumulate("sinkA_stall_by_dir", io.sinkA.valid && !block_A && !io.dirRead_s1.ready)
  XSPerfAccumulate("sinkB_stall_by_dir", io.sinkB.valid && !block_B && !io.dirRead_s1.ready)
  XSPerfAccumulate("sinkC_stall_by_dir", io.sinkC.valid && !block_C && !io.dirRead_s1.ready)

  XSPerfAccumulate("sinkA_stall_by_mshrTask", io.sinkA.valid && !block_A && io.dirRead_s1.ready && mshr_task_s1.valid)
  XSPerfAccumulate("sinkB_stall_by_mshrTask", io.sinkB.valid && !block_B && io.dirRead_s1.ready && mshr_task_s1.valid)
  XSPerfAccumulate("sinkC_stall_by_mshrTask", io.sinkC.valid && !block_C && io.dirRead_s1.ready && mshr_task_s1.valid)

  XSPerfAccumulate("sinkA_stall_by_mcp2", io.sinkA.valid && !block_A && io.dirRead_s1.ready && !mshr_task_s1.valid && ds_mcp2_stall)
  XSPerfAccumulate("sinkB_stall_by_mcp2", io.sinkB.valid && !block_B && io.dirRead_s1.ready && !mshr_task_s1.valid && ds_mcp2_stall)
  XSPerfAccumulate("sinkC_stall_by_mcp2", io.sinkC.valid && !block_C && io.dirRead_s1.ready && !mshr_task_s1.valid && ds_mcp2_stall)

  XSPerfAccumulate("sinkA_stall_by_sinkB", io.sinkA.valid && sink_ready_basic && !block_A && sinkValids(1) && !sinkValids(0))
  XSPerfAccumulate("sinkA_stall_by_sinkC", io.sinkA.valid && sink_ready_basic && !block_A && sinkValids(0))
  XSPerfAccumulate("sinkB_stall_by_sinkC", io.sinkB.valid && sink_ready_basic && !block_B && sinkValids(0))

}
