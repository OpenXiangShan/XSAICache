package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class MatrixPrefetchQueueEntry(implicit p: Parameters) extends PrefetchBundle {
  val req = new PrefetchReq
  val targetTag = UInt(MatrixPrefetchTagCodec.width.W)
}

/** Lossless FIFO with flow-through and per-line cancellation. Cancelled slots
  * drain in FIFO order even when the downstream port is blocked. Their space
  * is reclaimed on drain, not at the time a non-head slot is marked cancelled.
  */
class MatrixPrefetchQueue(entries: Int)(implicit p: Parameters) extends PrefetchModule {
  require(entries >= 2 && isPow2(entries))
  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(new MatrixPrefetchQueueEntry))
    val deq = Decoupled(new PrefetchReq)
    val cancel = Flipped(Valid(new PrefetchTrain))
    val cancelEnable = Input(Bool())
    val count = Output(UInt(log2Ceil(entries + 1).W))
    val dropped = Output(Bool())
  })
  val data = Reg(Vec(entries, new MatrixPrefetchQueueEntry))
  val occupied = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val cancelled = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val head = RegInit(0.U(log2Ceil(entries).W))
  val tail = RegInit(0.U(log2Ceil(entries).W))
  val count = RegInit(0.U(log2Ceil(entries + 1).W))
  val empty = count === 0.U
  val full = count === entries.U

  def matches(entry: MatrixPrefetchQueueEntry): Bool = {
    val demandTag = io.cancel.bits.matrixPrefetchTag.getOrElse(0.U)
    io.cancelEnable && io.cancel.valid &&
      MatrixPrefetchTagCodec.valid(entry.targetTag) && entry.targetTag === demandTag &&
      entry.req.tag === io.cancel.bits.tag && entry.req.set === io.cancel.bits.set
  }

  val front = Mux(empty, io.enq.bits, data(head))
  val frontValid = !empty || io.enq.valid
  val drop = matches(front) || (!empty && cancelled(head))
  val consume = frontValid && (drop || io.deq.ready)
  io.enq.ready := !full
  io.deq.valid := frontValid && !drop
  io.deq.bits := front.req
  io.count := count
  io.dropped := frontValid && drop

  // An empty FIFO may pass or cancel the input without storing it.
  val push = io.enq.fire && !(empty && consume)
  val pop = !empty && consume
  for (i <- 0 until entries) {
    when(occupied(i) && matches(data(i))) { cancelled(i) := true.B }
    when(pop && head === i.U) {
      occupied(i) := false.B
      cancelled(i) := false.B
    }
    when(push && tail === i.U) {
      data(i) := io.enq.bits
      occupied(i) := true.B
      cancelled(i) := matches(io.enq.bits)
    }
  }
  when(push) { tail := tail + 1.U }
  when(pop) { head := head + 1.U }
  when(push =/= pop) { count := Mux(push, count + 1.U, count - 1.U) }
  assert(count === PopCount(occupied), "Matrix prefetch queue occupancy mismatch")
  assert(!io.dropped || !io.deq.fire, "Cancelled prefetch was forwarded")
}
