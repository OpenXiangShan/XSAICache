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
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLMessages._
import freechips.rocketchip.tilelink.TLHints._
import xscache.coupledL2.prefetch.{MatrixPrefetchTagKey, PrefetchReq}
import utility.{MemReqSource, XSPerfAccumulate}
import xscache.common.{AliasKey, PrefetchKey}

class SinkA(implicit p: Parameters) extends L2Module {
  val io = IO(new Bundle() {
    val a = Flipped(DecoupledIO(new TLBundleA(edgeIn.bundle)))
    val prefetchReq = prefetchOpt.map(_ => Flipped(DecoupledIO(new PrefetchReq)))
    val task = DecoupledIO(new TaskBundle)
    
    // Interface with PutBuffer
    val pBufState = Input(new PutBufState)
    val putBufWrite = DecoupledIO(new PutBufWrite)

    val cmoAll = Option.when(cacheParams.enableL2Flush) (new IOCMOAll)
  })
  require(beatSize == 2)
  val (a_first, a_last, _, a_beat) = edgeIn.count(io.a)
  val a_putFull = io.a.bits.opcode === PutFullData
  val a_putPartial = io.a.bits.opcode === PutPartialData
  val a_put = a_putFull || a_putPartial
  val a_matrixKey = io.a.bits.user.lift(MatrixKey).getOrElse(0.U)
  val putDataFirstValid = RegInit(false.B)

  assert(!(io.a.valid && a_putPartial) || chiOpt.isDefined.B,
    "PutPartial merge is supported only by the CHI MSHR implementation")
  assert(!(io.a.valid && a_put && (io.a.bits.size =/= offsetBits.U ||
    io.a.bits.address(offsetBits-1, 0).orR)),
    "Matrix Put requires aligned, full-line-sized TL transactions")
  assert(!(io.a.valid && a_putFull && io.a.bits.mask =/= Fill(beatBytes, 1.U(1.W))),
    "Matrix PutFullData only supports full-beat masks; TODO: support masked PutFullData")
  assert(!(io.a.valid && a_put && a_matrixKey =/= "b01".U),
    "Matrix Put must carry Matrix Flag 2'b01")

  // flush L2 all control defines
  val set = Option.when(cacheParams.enableL2Flush)(RegInit(0.U(setBits.W))) 
  val way = Option.when(cacheParams.enableL2Flush)(RegInit(0.U(wayBits.W))) 
  val sIDLE :: sCMOREQ :: sWAITLINE :: sWAITMSHR :: sDONE :: Nil = Enum(5)
  val state = Option.when(cacheParams.enableL2Flush)(RegInit(sIDLE))
  val stateVal = state.getOrElse(sIDLE)
  val setVal = set.getOrElse(0.U)
  val wayVal = way.getOrElse(0.U)
  val cmoAllValid = stateVal === sCMOREQ
  val cmoAllBlock = stateVal === sCMOREQ || stateVal === sWAITLINE
  val cmoAllTaskValid = cmoAllValid && !putDataFirstValid
  val cmoAllBlocksA = cmoAllBlock && !putDataFirstValid
  io.cmoAll.foreach { cmoAll => cmoAll.l2FlushDone := stateVal === sDONE }
  io.cmoAll.foreach { cmoAll => cmoAll.cmoAllBlock := cmoAllBlock }

  def fromTLAtoTaskBundle(a: TLBundleA): TaskBundle = {
    val matrixKey = a.user.lift(MatrixKey).getOrElse(0.U)
    val task = Wire(new TaskBundle)
    task := 0.U.asTypeOf(new TaskBundle)
    task.channel := "b001".U
    task.txChannel := 0.U
    task.tag := parseAddress(a.address)._1
    task.set := Mux(cmoAllTaskValid, setVal, parseAddress(a.address)._2)
    task.off := parseAddress(a.address)._3
    task.alias.foreach(_ := a.user.lift(AliasKey).getOrElse(0.U))
    task.opcode := Mux(cmoAllTaskValid, CBOFlush, a.opcode)
    task.param := a.param
    task.size := a.size
    task.sourceId := a.source
    task.corrupt := a.corrupt
    task.bufIdx := 0.U(bufIdxBits.W)
    task.needProbeAckData := false.B
    task.mshrTask := false.B
    task.mshrId := 0.U(mshrBits.W)
    task.aliasTask.foreach(_ := false.B)
    task.useProbeData := false.B
    task.mshrRetry := false.B
    task.fromL2pft.foreach(_ := false.B)
    task.needHint.foreach(_ := a.user.lift(PrefetchKey).getOrElse(false.B))
    task.dirty := false.B
    task.way := Mux(cmoAllTaskValid, wayVal, 0.U(wayBits.W))
    task.meta := 0.U.asTypeOf(new MetaEntry)
    task.metaWen := false.B
    task.tagWen := false.B
    task.dsWen := false.B
    task.wayMask := 0.U(cacheParams.ways.W)
    task.reqSource := a.user.lift(utility.ReqSourceKey).getOrElse(MemReqSource.NoWhere.id.U)
    task.replTask := false.B
    task.matrixTask.foreach(_ := MatrixInfo.isMatrix(matrixKey))
    task.ameChannel.foreach(_ := a.user.lift(AmeChannelKey).getOrElse("b1000".U))
    task.ameIndex.foreach(_ := a.user.lift(AmeIndexKey).getOrElse(0.U))
    task.matrixPrefetchTag.foreach(_ := a.user.lift(MatrixPrefetchTagKey).getOrElse(0.U))
    task.vaddr.foreach(_ := a.user.lift(VaddrKey).getOrElse(0.U))
    task.pc.foreach(_ := a.user.lift(PCKey).getOrElse(0.U)) 
    //miss acquire keyword
    task.isKeyword.foreach(_ := a.echo.lift(IsKeywordKey).getOrElse(false.B))
    task.mergeA := false.B
    task.aMergeTask := 0.U.asTypeOf(new MergeTaskBundle)
    task.cmoAll := cmoAllTaskValid
    task.putPartial := !cmoAllTaskValid && task.opcode === PutPartialData
    task
  }
  def fromPrefetchReqtoTaskBundle(req: PrefetchReq): TaskBundle = {
    val task = Wire(new TaskBundle)
    val fullAddr = Cat(req.tag, req.set, 0.U(offsetBits.W))
    task := 0.U.asTypeOf(new TaskBundle)
    task.channel := "b001".U
    task.tag := parseAddress(fullAddr)._1
    task.set := parseAddress(fullAddr)._2
    task.off := 0.U
    task.alias.foreach(_ := 0.U)
    task.opcode := Hint
    task.param := Mux(req.needT, PREFETCH_WRITE, PREFETCH_READ)
    task.size := offsetBits.U
    task.sourceId := req.source
    task.corrupt := false.B
    task.bufIdx := 0.U(bufIdxBits.W)
    task.needProbeAckData := false.B
    task.mshrTask := false.B
    task.mshrId := 0.U(mshrBits.W)
    task.aliasTask.foreach(_ := false.B)
    task.useProbeData := false.B
    task.fromL2pft.foreach(_ := req.needAck)
    task.mshrRetry := false.B
    task.needHint.foreach(_ := false.B)
    task.dirty := false.B
    task.way := 0.U(wayBits.W)
    task.meta := 0.U.asTypeOf(new MetaEntry)
    task.metaWen := false.B
    task.tagWen := false.B
    task.dsWen := false.B
    task.wayMask := 0.U(cacheParams.ways.W)
    task.reqSource := req.pfSource
    task.replTask := false.B
    task.matrixTask.foreach(_ := false.B)
    task.ameChannel.foreach(_ := 0.U)
    task.ameIndex.foreach(_ := 0.U)
    task.matrixPrefetchTag.foreach(_ := 0.U)
    task.vaddr.foreach(_ := req.vaddr.getOrElse(0.U))
    task.pc.foreach(_ := 0.U)  
    task.isKeyword.foreach(_ := false.B)
    task.mergeA := false.B
    task.aMergeTask := 0.U.asTypeOf(new MergeTaskBundle)
    task
  }
  if (prefetchOpt.nonEmpty) {
    val aTask = fromTLAtoTaskBundle(io.a.bits)
    aTask.bufIdx := Mux(a_put, io.pBufState.entryIdx, 0.U(bufIdxBits.W))
    val aTaskValid = io.a.valid && !cmoAllBlocksA && (!a_put || a_last && io.putBufWrite.ready)
    // A full-line Put uses two TileLink beats. The first beat only writes the
    // PutBuffer and does not consume the MainPipe task port, so use that idle
    // slot to drain one queued prefetch. The final Put beat and all ordinary
    // A-channel tasks retain priority over prefetch traffic.
    val prefetchCanIssue = !aTaskValid && !putDataFirstValid && !cmoAllTaskValid
    val prefetchTaskValid = io.prefetchReq.get.valid && prefetchCanIssue
    io.task.valid := aTaskValid || prefetchTaskValid || cmoAllTaskValid
    io.task.bits := Mux(
      aTaskValid || cmoAllTaskValid,
      aTask,
      fromPrefetchReqtoTaskBundle(io.prefetchReq.get.bits
    ))
    io.prefetchReq.get.ready := io.task.ready && prefetchCanIssue
  } else {
    val aTask = fromTLAtoTaskBundle(io.a.bits)
    aTask.bufIdx := Mux(a_put, io.pBufState.entryIdx, 0.U(bufIdxBits.W))
    io.task.valid := io.a.valid && !cmoAllBlocksA && (!a_put || a_last && io.putBufWrite.ready) || cmoAllTaskValid
    io.task.bits := aTask
  }

  io.a.ready := !cmoAllBlocksA &&
    Mux(
      a_put,
      Mux(
        a_last,
        io.task.ready && io.putBufWrite.ready,
        io.putBufWrite.ready
      ),
      io.task.ready
    )

  io.putBufWrite.valid := io.a.fire && a_put
  io.putBufWrite.bits.data := io.a.bits.data
  io.putBufWrite.bits.mask := io.a.bits.mask
  io.putBufWrite.bits.beat := a_beat
  io.putBufWrite.bits.first := a_first
  io.putBufWrite.bits.last := a_last

  when (io.a.fire && a_put && a_first && !a_last) {
    putDataFirstValid := true.B
  }
  when (io.a.fire && a_put && a_last) {
    putDataFirstValid := false.B
  }

  /*
   Flush L2 All means search all L2$ VALID cacheLine and RELEASE to Downwords memory:
   -------------------------------------------------------------------------------------------------------
          Step by Step                                                   |    Interface 
   ----------------------------------------------------------------------|--------------------------------
   0. Core initiate flush L2$ All operation                              |  io.cmoAll.l2Flush 
   1. wait all mshrs done, block sinkA/C by ready until l2 flush done    |  io.cmoAll.cmoAllBlock 
   2. search all cacheline set with a loop (0 ~ numSets)                 |  io.task.set
   3. for each set, search all ways with a loop (0 ~ numWays)            |  io.task.way
   4. if cacheline is VALID, after cmo flush, Mainpipe send back resp    |  io.cmoAll.cmoLineDone
   5. if cacheline is INVALID, MainPipe drop it and send back resp       |  io.cmoAll.cmoLineDone
   6. after all slices is flushed, inform Core                           |  io.cmoAll.l2FlushDone 
   7. after all slices is flushed, exit coherency                        |  CoupledL2.io.chi.syscoreq
   ---------------------------------------------------------------------------------------------------------*/
  val l2Flush = io.cmoAll.map(_.l2Flush).getOrElse(false.B)
  val mshrValid = io.cmoAll.map(_.mshrValid).getOrElse(false.B)
  val cmoLineDone = io.cmoAll.map(_.cmoLineDone).getOrElse(false.B)

  when (stateVal === sIDLE && l2Flush && !mshrValid) {
    state.foreach { _ := sCMOREQ }
  }
  when (stateVal === sCMOREQ && io.task.fire && cmoAllTaskValid) {
    state.foreach { _ := sWAITLINE }
  }
  when (stateVal === sWAITLINE && cmoLineDone) {
    when (setVal === (cacheParams.sets-1).U && wayVal === (cacheParams.ways-1).U) { 
      state.foreach { _ := sDONE }
    }.otherwise {
      when (wayVal === (cacheParams.ways-1).U) {
        way.foreach { _ := 0.U }
        set.foreach { _ := setVal + 1.U }
      }.otherwise {
        way.foreach { _ := wayVal + 1.U }
      }
      when (mshrValid) {
        state.foreach { _ := sCMOREQ }
      }.otherwise {
        state.foreach { _ := sWAITMSHR }
      }
    }
  }
  when (stateVal === sWAITMSHR && !mshrValid) {
    state.foreach { _ := sCMOREQ }
  }

  // Performance counters
  // num of reqs
  XSPerfAccumulate("sinkA_req", io.task.fire)
  XSPerfAccumulate("sinkA_acquire_req", io.a.fire && (io.a.bits.opcode === AcquirePerm || io.a.bits.opcode === AcquireBlock))
  XSPerfAccumulate("sinkA_acquireblock_req", io.a.fire && io.a.bits.opcode === AcquireBlock)
  XSPerfAccumulate("sinkA_acquireperm_req", io.a.fire && io.a.bits.opcode === AcquirePerm)
  XSPerfAccumulate("sinkA_get_req", io.a.fire && io.a.bits.opcode === Get)
  prefetchOpt.foreach {
    _ =>
      XSPerfAccumulate("sinkA_prefetch_req", io.prefetchReq.get.fire)
      XSPerfAccumulate("sinkA_prefetch_from_l2", io.prefetchReq.get.bits.fromL2 && io.prefetchReq.get.fire)
      XSPerfAccumulate("sinkA_prefetch_from_l1", !io.prefetchReq.get.bits.fromL2 && io.prefetchReq.get.fire)
      XSPerfAccumulate("sinkA_prefetch_with_put_first",
        io.prefetchReq.get.fire && io.a.fire && a_putFull && a_first && !a_last)
  }

  // cycels stalled by mainpipe
  val stall = io.task.valid && !io.task.ready
  XSPerfAccumulate("sinkA_stall_by_mainpipe", stall)
  XSPerfAccumulate("sinkA_acquire_stall_by_mainpipe", stall &&
    (io.task.bits.opcode === AcquireBlock || io.task.bits.opcode === AcquirePerm))
  XSPerfAccumulate("sinkA_get_stall_by_mainpipe", stall && io.task.bits.opcode === Get)
  XSPerfAccumulate("sinkA_put_stall_by_mainpipe", stall &&
    (io.task.bits.opcode === PutFullData || io.task.bits.opcode === PutPartialData))
  prefetchOpt.foreach { _ => XSPerfAccumulate("sinkA_prefetch_stall_by_mainpipe", stall && io.task.bits.opcode === Hint) }
}
