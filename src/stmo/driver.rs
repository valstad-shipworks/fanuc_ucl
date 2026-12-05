#![allow(clippy::unnecessary_map_on_constructor, clippy::useless_conversion)]

use std::{
    collections::VecDeque,
    io,
    net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use cfg_mixin::cfg_mixin;
use crossbeam_channel::{Receiver as CommandReceiver, Sender as CommandSender};
use event_listener::{Event, Listener};
use fast_talker::{
    SocketError,
    options::{ReportSummary, SocketOption, ThreadOption},
    sockets,
};
use flume::{Receiver, Sender, TrySendError};

use crate::{
    TelemetrySink,
    joints::JointDataSizeError,
    stmo::{
        JointMovementLimit,
        buffer::{ControllerBuffer, SeqVerdict},
        proto::{
            AbortPacket, CommandPositionRequestPacket, CommandPositionResponsePacket, IoType,
            MotionCommandPacket, RobotStatusPacket, RxPackets, StartMode, StopPacket,
            ThresholdTableRequestPacket, TxPackets, VersionNumberRequestPacket,
        },
        stmo_handle::StmoHandle,
        types::{
            AxisMotionConstraint, JointMovementLimits, RxStorage, StmoCounters, StmoStats,
            StmoStatsHandle, StreamMotionError,
        },
    },
    thread_util::{GeneralThreadError, ThreadHandle},
    time_util::host_now,
    tuning::{self, SocketRole, ThreadRole, TuningReport},
};

use mio::net::UdpSocket as MioUdpSocket;
use mio::{Events, Interest, Poll, Token, Waker};

#[cfg(feature = "py")]
use pyo3::prelude::*;

/// Packets the I/O thread queues for the driver before it drops the oldest:
/// about 8 s of statuses at 125 Hz. The driver keeps far fewer.
const TO_DRIVER_CAPACITY: usize = 1024;

const TOK_SOCKET: Token = Token(0);
const TOK_WAKER: Token = Token(1);

/// Shared sink observing STMO traffic: outgoing [`TxPackets`], incoming [`RxPackets`].
pub type StmoTelemetry = Arc<dyn TelemetrySink<TxPackets, RxPackets>>;

/// Whether a failed send left the datagram entirely inside this host.
///
/// The controller faults both on a command it never receives and on a sequence
/// number it receives twice, so a resend is only safe when the first attempt
/// provably put nothing on the wire. These are those errors, and all of them
/// clear on their own: the socket buffer or qdisc is momentarily full
/// (`EAGAIN`, `ENOBUFS`, `ENOMEM`), or a signal interrupted the call
/// (`EINTR`). Anything else — `ECONNREFUSED` from an ICMP reply, an
/// unreachable route, a bad argument — either means the peer already saw
/// something or that retrying cannot help.
fn is_transient_send_error(e: &io::Error) -> bool {
    let by_kind = matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    );
    #[cfg(unix)]
    let by_errno = e
        .raw_os_error()
        .is_some_and(|raw| raw == libc::ENOBUFS || raw == libc::ENOMEM);
    #[cfg(not(unix))]
    let by_errno = false;
    by_kind || by_errno
}

/// Scratch buffers for one I/O thread. Held outside the context so the receive
/// path can be pumped from inside a send retry without aliasing `self`.
struct IoBufs {
    rx: [u8; 2048],
    tx: [u8; 1024],
}

impl IoBufs {
    fn new() -> Self {
        Self {
            rx: [0; 2048],
            tx: [0; 1024],
        }
    }
}

#[cfg_attr(not(unix), allow(dead_code))]
enum Readiness {
    Readable,
    TimedOut,
    /// Nothing can tell; the caller sleeps instead.
    Unknown,
}

/// Waits up to `timeout` for `socket` to have something to read or an error
/// queued. `poll(2)` rather than `ppoll(2)`, at millisecond resolution, so a
/// simulated host can serve it.
#[cfg(unix)]
fn wait_readable(socket: &MioUdpSocket, timeout: Duration) -> Readiness {
    use std::os::fd::AsRawFd;
    let mut fd = libc::pollfd {
        fd: socket.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    let ms = timeout.as_micros().div_ceil(1000).min(i32::MAX as u128) as libc::c_int;
    // SAFETY: one valid pollfd, and the count says so.
    match unsafe { libc::poll(&mut fd, 1, ms) } {
        0 => Readiness::TimedOut,
        n if n > 0 && fd.revents & libc::POLLNVAL == 0 => Readiness::Readable,
        _ => Readiness::Unknown,
    }
}

#[cfg(not(unix))]
fn wait_readable(_socket: &MioUdpSocket, _timeout: Duration) -> Readiness {
    Readiness::Unknown
}

#[derive(Debug, Clone)]
enum MaybeMany<T: Clone> {
    One(T),
    Many(Vec<T>),
}

const DRIVER: &str = "stmo";

/// A `read_io` request carried by every hold filler: type, index, mask.
type HoldReadIo = (IoType, u16, u16);

enum ToThreadMessage {
    Start(StartMode),
    Abort,
    ThresholdTableRequest(ThresholdTableRequestPacket),
    /// A change to how statuses are answered, stamped with the instant the
    /// caller made it.
    Answer(Instant, AnswerChange),
}

/// Everything that changes the reply to a status. Each applies only to
/// statuses received strictly after its stamp, so a change made while reacting
/// to status `k` takes effect at `k + 1` however quickly the caller reacts.
#[derive(Debug)]
enum AnswerChange {
    Motion {
        cmds: MaybeMany<MotionCommandPacket>,
        handle: Option<StmoHandle>,
        more_follows: bool,
    },
    Stop(StopPacket),
    HoldReadIo(Option<HoldReadIo>),
    ControlLoop(bool),
}

#[derive(Debug)]
struct QueuedMotion {
    cmds: MaybeMany<MotionCommandPacket>,
    handle: Option<StmoHandle>,
    more_follows: bool,
}

#[derive(Debug)]
struct StreamMotionContext {
    socket: MioUdpSocket,
    from_driver: CommandReceiver<ToThreadMessage>,
    to_driver: Sender<RxPackets>,
    /// The receiving end of `to_driver`, held to drop the oldest packet when a
    /// consumer stops reading, so the queue never grows inside this thread.
    to_driver_overflow: Receiver<RxPackets>,
    protocol_version: u32,
    send_last_command: bool,
    last_command_position_request_time: Instant,
    motion_command_queue: VecDeque<QueuedMotion>,
    hold_read_io: Option<HoldReadIo>,
    /// Whether the caller answers each status itself; see [`StmoControlLoop`].
    control_loop: bool,
    /// `more_follows` of the last batch the queue finished.
    stream_open: bool,
    stop_sent: bool,
    /// A stop was asked for since the last start: statuses are answered with
    /// the stop, never with motion.
    stopping: bool,
    /// Consecutive stale statuses, and consecutive cycles withheld on a full
    /// controller buffer: each episode is logged once, at its start, so a
    /// bad link does not log on every cycle of the hard loop.
    stale_streak: u32,
    withheld_streak: u32,
    itl: Arc<(Event, AtomicBool)>,
    telemetry: Option<StmoTelemetry>,
    counters: Arc<StmoCounters>,
    err_flag: Arc<AtomicBool>,
    consecutive_send_failures: u32,
    /// Whether the kernel queues transmit errors on `socket` (Linux only).
    report_tx_errors: bool,
    tx_errors: Vec<SocketError>,
    buffer: ControllerBuffer,
    /// Newest status not yet answered. Only the newest is worth a command — answering an older one would command a
    /// cycle that has already passed — but every status reaches consumers
    /// through `to_driver` regardless.
    pending_status: Option<(Instant, RobotStatusPacket)>,
    /// Caller changes waiting for a status received after their stamp.
    held: VecDeque<(Instant, AnswerChange)>,
    /// Set while inside a send retry, so pumped statuses are attributed there.
    retrying: bool,
    /// Model counters already added to the shared, cumulative ones.
    published_underruns: u64,
    published_lost: u64,
    /// The status packet-rate bits last logged, so only a change is.
    reported_packet_rate: u32,
}

impl StreamMotionContext {
    const COMMAND_POSITION_RATE: Duration = Duration::from_millis(128);
    /// Failed sends in a row before the connection is declared errored.
    const SEND_FAILURE_LIMIT: u32 = 4;
    /// Gap between attempts while a send is blocked, slept rather than spun:
    /// this thread outranks everything else on its CPU, so a spin would hold
    /// the CPU for the whole retry. Short enough to land several attempts
    /// inside one cycle; statuses that arrive meanwhile wake the wait early
    /// and are pumped.
    const RETRY_INTERVAL: Duration = Duration::from_millis(1);
    /// Absolute ceiling on one retry, in case the controller model is wrong
    /// about how much runway is left.
    const MAX_RETRY: Duration = Duration::from_millis(250);
    /// Retry window for control packets, which the buffer model says nothing
    /// about.
    const CONTROL_SEND_TIMEOUT: Duration = Duration::from_millis(24);
    /// Responses per poll wakeup, so a peer streaming faster than we can answer
    /// cannot hold the loop.
    const MAX_RESPONSES_PER_WAKE: u32 = 32;

    #[allow(clippy::too_many_arguments)]
    fn new(
        from_driver: CommandReceiver<ToThreadMessage>,
        to_driver: Sender<RxPackets>,
        to_driver_overflow: Receiver<RxPackets>,
        socket: MioUdpSocket,
        itl: Arc<(Event, AtomicBool)>,
        send_last_command: bool,
        telemetry: Option<StmoTelemetry>,
        counters: Arc<StmoCounters>,
        err_flag: Arc<AtomicBool>,
        report_tx_errors: bool,
        buffer_size_before_drain: u8,
    ) -> Self {
        Self {
            from_driver,
            to_driver,
            to_driver_overflow,
            socket,
            protocol_version: 0,
            // Backdated so the first request fires immediately.
            last_command_position_request_time: Instant::now()
                .checked_sub(Self::COMMAND_POSITION_RATE)
                .unwrap_or_else(Instant::now),
            motion_command_queue: VecDeque::new(),
            hold_read_io: None,
            control_loop: false,
            stream_open: false,
            stop_sent: false,
            stopping: false,
            stale_streak: 0,
            withheld_streak: 0,
            itl,
            send_last_command,
            telemetry,
            counters,
            err_flag,
            consecutive_send_failures: 0,
            report_tx_errors,
            tx_errors: Vec::with_capacity(8),
            buffer: ControllerBuffer::new(buffer_size_before_drain),
            pending_status: None,
            held: VecDeque::new(),
            retrying: false,
            published_underruns: 0,
            published_lost: 0,
            reported_packet_rate: 0,
        }
    }

    /// Offers `tx` to the socket once.
    fn send_once(&mut self, tx: &TxPackets, buf: &[u8]) -> Result<(), StreamMotionError> {
        match self.socket.send(buf) {
            Ok(written) if written == buf.len() => {
                if let Some(sink) = &self.telemetry {
                    sink.sent(tx, host_now());
                }
                Ok(())
            }
            Ok(written) => {
                self.counters.short_sends.fetch_add(1, Ordering::Relaxed);
                tracing::error!(
                    written,
                    expected = buf.len(),
                    "STMO UDP send truncated the packet"
                );
                Err(StreamMotionError::Io(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "short UDP send",
                )))
            }
            Err(e) => Err(StreamMotionError::from(e)),
        }
    }

    /// Sends `tx`, re-offering the same datagram while the socket refuses it.
    ///
    /// Only errors where the packet provably never left this host are retried,
    /// so the controller can never see a repeated sequence number. `budget`
    /// bounds the attempt; for motion commands the caller derives it from how
    /// long the controller's buffer can keep the robot moving without us.
    ///
    /// Between attempts the receive path is pumped. A controller whose status
    /// stream is fine while our transmit side is blocked must not have its
    /// telemetry starved, and the cycles that arrive meanwhile become the
    /// catch-up burst once this lands.
    fn send_retrying(
        &mut self,
        what: &'static str,
        tx: TxPackets,
        io: &mut IoBufs,
        budget: Duration,
        version_override: Option<u32>,
    ) -> bool {
        let version = version_override.unwrap_or(self.protocol_version);
        let n = match tx.encode_into(version, &mut io.tx) {
            Ok(n) => n,
            Err(e) => {
                tracing::error!(packet = what, error = %e, "STMO encode failed");
                return false;
            }
        };

        let start = Instant::now();
        // A connection already declared errored gets one attempt per packet:
        // retrying only delays the consumer seeing it.
        let budget = if self.err_flag.load(Ordering::Relaxed) {
            Duration::ZERO
        } else {
            budget.min(Self::MAX_RETRY)
        };
        let mut attempts: u32 = 0;

        let failure = loop {
            attempts += 1;
            match self.send_once(&tx, &io.tx[..n]) {
                Ok(()) => {
                    if attempts > 1 {
                        self.counters.send_retries.fetch_add(1, Ordering::Relaxed);
                        tracing::debug!(
                            packet = what,
                            attempts,
                            elapsed_us = start.elapsed().as_micros(),
                            "STMO send landed after retry"
                        );
                    }
                    self.consecutive_send_failures = 0;
                    return true;
                }
                Err(StreamMotionError::Io(ref e)) if is_transient_send_error(e) => {
                    let elapsed = start.elapsed();
                    if elapsed >= budget {
                        break io::Error::from(e.kind()).to_string();
                    }
                    // Pumping keeps consumers fed and drains the runway as
                    // cycles pass, so a command that is already late gives up
                    // sooner than a fresh one.
                    self.retrying = true;
                    self.pump_rx(io);
                    let wait = Self::RETRY_INTERVAL.min(budget - elapsed);
                    self.wait_for_retry(io, Instant::now() + wait);
                    self.retrying = false;
                }
                Err(e) => {
                    tracing::error!(packet = what, error = %e, "STMO UDP send error");
                    break e.to_string();
                }
            }
        };

        self.fail_send(what, &failure);
        false
    }

    /// Sleeps until `until`, pumping every status that arrives meanwhile. A
    /// wake that brings nothing to read (an error the queue cannot clear, a
    /// spurious return) sleeps out the rest, so this never spins.
    fn wait_for_retry(&mut self, io: &mut IoBufs, until: Instant) {
        loop {
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            match wait_readable(&self.socket, left) {
                Readiness::Readable => {
                    self.drain_tx_errors();
                    if self.pump_rx(io) == 0 {
                        std::thread::sleep(until.saturating_duration_since(Instant::now()));
                        return;
                    }
                }
                Readiness::TimedOut => return,
                Readiness::Unknown => {
                    std::thread::sleep(left);
                    return;
                }
            }
        }
    }

    fn fail_send(&mut self, what: &'static str, detail: &str) {
        self.consecutive_send_failures += 1;
        let total = self.counters.send_failures.fetch_add(1, Ordering::Relaxed) + 1;
        tracing::error!(
            packet = what,
            detail,
            consecutive = self.consecutive_send_failures,
            total,
            "STMO send failed"
        );
        self.drain_tx_errors();
        if self.consecutive_send_failures >= Self::SEND_FAILURE_LIMIT {
            self.err_flag.store(true, Ordering::SeqCst);
        }
    }

    /// Sends a queued motion command, returning whether the controller can be
    /// assumed to have it.
    ///
    /// A command that never made it onto the wire goes back to the head of the
    /// queue with its handle unfulfilled: its sequence number is still unused
    /// on the controller, so the next cycle can fill the gap rather than skip
    /// the trajectory point.
    fn send_motion(
        &mut self,
        what: &'static str,
        cmd: MotionCommandPacket,
        handle: Option<StmoHandle>,
        io: &mut IoBufs,
    ) -> bool {
        let budget = self.buffer.runway();
        if self.send_retrying(what, TxPackets::MotionCommand(cmd), io, budget, None) {
            self.buffer.commanded(cmd.seq);
            if cmd.last_command {
                self.buffer.stream_ended();
            }
            if let Some(h) = handle {
                h.set();
            }
            true
        } else {
            self.motion_command_queue.push_front(QueuedMotion {
                cmds: MaybeMany::One(cmd),
                handle,
                more_follows: self.stream_open,
            });
            false
        }
    }

    /// Reports transmit errors the kernel would otherwise only have counted
    /// internally. Also clears the error queue, which the poller needs: while
    /// it holds an entry the socket stays permanently readable.
    fn drain_tx_errors(&mut self) {
        if !self.report_tx_errors {
            return;
        }
        let _ = sockets::socket_errors(&self.socket, &mut self.tx_errors);
        if self.tx_errors.is_empty() {
            return;
        }
        self.counters
            .tx_errors
            .fetch_add(self.tx_errors.len() as u64, Ordering::Relaxed);
        for err in self.tx_errors.drain(..) {
            tracing::error!(
                errno = err.errno,
                origin = %err.origin,
                "STMO packet dropped on the transmit path: {err}"
            );
        }
    }

    fn next_motion_command(&mut self) -> Option<(MotionCommandPacket, Option<StmoHandle>)> {
        loop {
            let should_pop_entry = match &self.motion_command_queue.front()?.cmds {
                MaybeMany::One(_) => true,
                MaybeMany::Many(vec) => vec.len() <= 1,
            };

            if should_pop_entry {
                let entry = self.motion_command_queue.pop_front()?;
                self.stream_open = entry.more_follows;
                match entry.cmds {
                    MaybeMany::One(cmd) => return Some((cmd, entry.handle)),
                    MaybeMany::Many(mut vec) => {
                        if let Some(cmd) = vec.pop() {
                            return Some((cmd, entry.handle));
                        } else {
                            // empty batch — fulfill handle and try next entry
                            if let Some(h) = entry.handle {
                                h.set();
                            }
                            continue;
                        }
                    }
                }
            } else {
                // Many with >1 element — pop one without consuming the handle yet
                if let Some(QueuedMotion {
                    cmds: MaybeMany::Many(vec),
                    ..
                }) = self.motion_command_queue.front_mut()
                {
                    return vec.pop().map(|c| (c, None));
                }
                return None;
            }
        }
    }

    /// Drains the socket, forwarding every decoded packet to the driver and the
    /// telemetry sink and folding each status into the controller model.
    ///
    /// This is the only place packets are read, so it is safe to call from
    /// inside a send retry — consumers keep receiving while the transmit side
    /// is blocked. Only the newest status is parked for a reply.
    fn pump_rx(&mut self, io: &mut IoBufs) -> u32 {
        let mut statuses = 0;
        loop {
            match self.socket.recv(&mut io.rx) {
                Ok(n) if n > 0 => {
                    let Some(rx) = RxPackets::decode_from(&io.rx[..n]) else {
                        tracing::warn!(len = n, "Received unknown packet: {:02X?}", &io.rx[..n]);
                        continue;
                    };
                    if let Some(sink) = &self.telemetry {
                        sink.received(&rx, host_now());
                    }
                    tracing::trace!(packet = ?rx, "Received packet");
                    if let RxPackets::VersionNumberResponse(vn) = &rx {
                        self.protocol_version = vn.version;
                        tracing::info!(
                            version = self.protocol_version,
                            "Detected Stream Motion protocol version"
                        );
                    }
                    let received_at = Instant::now();
                    if let RxPackets::RobotStatus(state) = &rx {
                        statuses += 1;
                        self.counters
                            .statuses_received
                            .fetch_add(1, Ordering::Relaxed);
                        if self.buffer.saw_status(state.seq, received_at) {
                            self.pending_status = Some((received_at, *state));
                        } else {
                            self.note_stale(state.seq);
                        }
                        // Cycle-driven consumers wait on this; notifying as
                        // soon as the packet lands keeps them in step even when
                        // the reply is still being retried.
                        if self.itl.1.load(Ordering::SeqCst) {
                            self.itl.0.notify(1);
                        }
                    }
                    self.forward(rx);
                }
                Ok(_) => {
                    tracing::warn!("Received empty packet");
                    continue;
                }
                Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
                // A port unreachable an earlier send drew, reported on this
                // receive. The socket stays usable, and readiness only re-arms
                // once a receive would block (mio on IOCP, edge-triggered epoll).
                Err(ref e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::ConnectionReset | io::ErrorKind::ConnectionRefused
                    ) =>
                {
                    tracing::debug!(error = %e, "STMO receive reported a port unreachable");
                    continue;
                }
                Err(e) => {
                    tracing::error!(error = %e, "Error receiving packet");
                    break;
                }
            }
        }
        if statuses > 0 {
            self.publish_gauges();
            if self.retrying {
                self.counters
                    .statuses_during_retry
                    .fetch_add(statuses as u64, Ordering::Relaxed);
            }
        }
        statuses
    }

    /// Hands `rx` to the driver, dropping the oldest queued packet when the
    /// consumer has stopped reading.
    fn forward(&mut self, rx: RxPackets) {
        match self.to_driver.try_send(rx) {
            Ok(()) | Err(TrySendError::Disconnected(_)) => {}
            Err(TrySendError::Full(rx)) => {
                let _ = self.to_driver_overflow.try_recv();
                self.counters
                    .dropped_to_driver
                    .fetch_add(1, Ordering::Relaxed);
                let _ = self.to_driver.try_send(rx);
            }
        }
    }

    /// Mirrors the controller model into the counters consumers read.
    fn publish_gauges(&mut self) {
        self.counters
            .buffer_depth
            .store(self.buffer.depth() as u64, Ordering::Relaxed);
        self.counters
            .cycle_us
            .store(self.buffer.cycle().as_micros() as u64, Ordering::Relaxed);
        let underruns = self.buffer.underruns();
        self.counters.underruns.fetch_add(
            underruns.saturating_sub(self.published_underruns),
            Ordering::Relaxed,
        );
        self.published_underruns = underruns;
        let lost = self.buffer.lost_statuses();
        self.counters
            .lost_statuses
            .fetch_add(lost.saturating_sub(self.published_lost), Ordering::Relaxed);
        self.published_lost = lost;
    }

    /// Applies every held change stamped strictly before `received_at`,
    /// returning whether one of them was a stop.
    fn apply_held_before(&mut self, received_at: Instant, io: &mut IoBufs) -> bool {
        let mut stopped = false;
        while self.held.front().is_some_and(|(at, _)| *at < received_at) {
            if let Some((_, change)) = self.held.pop_front() {
                stopped |= matches!(change, AnswerChange::Stop(_));
                self.apply_change(change, io);
            }
        }
        stopped
    }

    fn apply_change(&mut self, change: AnswerChange, io: &mut IoBufs) {
        match change {
            AnswerChange::Motion {
                cmds,
                handle,
                more_follows,
            } => self.motion_command_queue.push_back(QueuedMotion {
                cmds,
                handle,
                more_follows,
            }),
            AnswerChange::Stop(pkt) => {
                // Nothing queued is sent after a stop: its handles resolve now,
                // so no caller waits on motion that will never go out.
                for queued in self.motion_command_queue.drain(..) {
                    if let Some(h) = queued.handle {
                        h.set();
                    }
                }
                self.stopping = true;
                self.stop_sent |= self.send_retrying(
                    "stop",
                    TxPackets::Stop(pkt),
                    io,
                    Self::CONTROL_SEND_TIMEOUT,
                    None,
                );
                self.buffer.stream_ended();
                self.stream_open = false;
            }
            AnswerChange::HoldReadIo(req) => self.hold_read_io = req,
            AnswerChange::ControlLoop(on) => self.control_loop = on,
        }
    }

    /// Answers one status: fills any sequences the controller was never given,
    /// then commands the current cycle.
    fn respond(
        &mut self,
        received_at: Instant,
        state: &RobotStatusPacket,
        io: &mut IoBufs,
        prev: &mut PrevCommand,
    ) {
        if self.apply_held_before(received_at, io) {
            // The stop went out in this status's place.
            self.buffer.settled(state.seq);
        } else if self.stopping {
            // A controller still sending statuses after a stop did not take
            // it (one lost datagram is enough): every status is answered with
            // the stop again, never with motion, until a new start.
            self.counters.repeated_stops.fetch_add(1, Ordering::Relaxed);
            self.send_retrying(
                "stop",
                TxPackets::Stop(StopPacket {}),
                io,
                Duration::ZERO,
                None,
            );
            self.buffer.settled(state.seq);
        } else {
            self.respond_inner(state, io, prev);
        }
        self.publish_gauges();
    }

    fn note_stale(&mut self, seq: u32) {
        self.counters.stale_statuses.fetch_add(1, Ordering::Relaxed);
        if self.stale_streak == 0 {
            tracing::debug!(seq, "Stale STMO status, not commanding");
        }
        self.stale_streak += 1;
    }

    fn respond_inner(
        &mut self,
        state: &RobotStatusPacket,
        io: &mut IoBufs,
        prev: &mut PrevCommand,
    ) {
        let outstanding = match self.buffer.plan(state.seq) {
            SeqVerdict::Command { outstanding } => outstanding,
            SeqVerdict::Resync => {
                tracing::warn!(seq = state.seq, "STMO sequence restarted, resyncing");
                0
            }
            SeqVerdict::Stale => {
                self.note_stale(state.seq);
                return;
            }
        };
        if self.stale_streak > 0 {
            tracing::debug!(statuses = self.stale_streak, "STMO statuses current again");
            self.stale_streak = 0;
        }

        if !state.status_bits().ready_for_commands() {
            // Nothing is owed for a cycle the controller was not taking
            // commands in.
            self.buffer.settled(state.seq);
            return;
        }
        let rate = state.status_bits().packet_rate() as u32;
        if rate != 0 && rate != self.reported_packet_rate {
            tracing::debug!(rate, "Robot status packet rate");
        }
        self.reported_packet_rate = rate;

        if outstanding > 0 {
            self.counters
                .missed_status_cycles
                .fetch_add(outstanding as u64, Ordering::Relaxed);
        }

        // Under a control loop the caller owns the cadence; bursting would
        // desync their status/command pairing.
        let burst = if self.control_loop {
            0
        } else {
            self.buffer.burst_for(outstanding)
        };
        if burst > 0 {
            tracing::warn!(
                seq = state.seq,
                outstanding,
                burst,
                depth = self.buffer.depth(),
                "STMO cycles unanswered, refilling controller buffer"
            );
        }
        for i in 0..burst {
            let Some((mut cmd, handle)) = self.next_motion_command() else {
                break;
            };
            // The missed sequences were never given to the controller, so
            // filling them is a resend rather than a repeat.
            cmd.seq = state.seq.wrapping_sub(burst - i);
            prev.record(cmd, true);
            self.counters
                .catchup_commands
                .fetch_add(1, Ordering::Relaxed);
            if !self.send_motion("motion_command_catchup", cmd, handle, io) {
                break;
            }
        }

        if self.buffer.headroom() == 0 {
            // One more would overflow the controller and fault it. It drains a
            // command this cycle, so the slot reopens on the next.
            self.counters.overflow_skips.fetch_add(1, Ordering::Relaxed);
            if self.withheld_streak == 0 {
                tracing::warn!(seq = state.seq, "STMO controller buffer full, withholding");
            }
            self.withheld_streak += 1;
            self.buffer.settled(state.seq);
            return;
        }
        if self.withheld_streak > 0 {
            tracing::debug!(
                cycles = self.withheld_streak,
                "STMO controller buffer open again"
            );
            self.withheld_streak = 0;
        }

        if let Some((mut cmd, handle)) = self.next_motion_command() {
            cmd.seq = state.seq;
            if prev.fillers > 0 {
                tracing::debug!(
                    seq = state.seq,
                    filler_cycles = prev.fillers,
                    starved_us = prev.fillers as u128 * self.buffer.cycle().as_micros(),
                    "STMO queue refilled"
                );
            }
            prev.record(cmd, true);
            if cmd.last_command {
                tracing::trace!("Last motion command sent");
            }
            self.send_motion("motion_command", cmd, handle, io);
        } else if state.status_bits().command_received() && !self.control_loop {
            if let Some(held) = prev.packet {
                let mut cmd = MotionCommandPacket::filler(state, &held, self.send_last_command);
                cmd.seq = state.seq;
                if let Some((io_type, index, mask)) = self.hold_read_io {
                    cmd.set_read_io(io_type, index, mask);
                }
                if self.stream_open {
                    self.counters
                        .mid_stream_fillers
                        .fetch_add(1, Ordering::Relaxed);
                    if prev.fillers == 0 {
                        tracing::warn!(
                            target: "fanuc_ucl::stmo",
                            seq = state.seq,
                            "STMO mid-stream hold filler"
                        );
                    }
                } else {
                    self.counters.idle_holds.fetch_add(1, Ordering::Relaxed);
                }
                if prev.fillers == 0 {
                    let want = held.position();
                    let actual = state.joints_raw();
                    tracing::debug!(
                        seq = cmd.seq,
                        prev_real = prev.was_real,
                        j1_held = want[0],
                        j1_actual = actual[0],
                        rail_held = want[6],
                        rail_actual = actual[6],
                        "STMO queue starved, holding setpoint"
                    );
                }
                prev.record(cmd, false);
                if self.send_retrying(
                    "motion_command_filler",
                    TxPackets::MotionCommand(cmd),
                    io,
                    self.buffer.runway(),
                    None,
                ) {
                    self.buffer.commanded(cmd.seq);
                    if cmd.last_command {
                        self.buffer.stream_ended();
                    }
                }
            } else {
                // Nothing has ever been commanded, so there is no setpoint to
                // hold and no debt for this cycle.
                self.buffer.settled(state.seq);
            }
        } else {
            self.buffer.settled(state.seq);
        }
    }

    fn drain_driver(&mut self, io: &mut IoBufs) {
        while let Ok(tx) = self.from_driver.try_recv() {
            match tx {
                ToThreadMessage::Start(mode) => {
                    self.stop_sent = false;
                    self.stopping = false;
                    self.send_retrying(
                        "start",
                        mode.packet(),
                        io,
                        Self::CONTROL_SEND_TIMEOUT,
                        Some(3),
                    );
                    self.send_retrying(
                        "version_number_request",
                        TxPackets::VersionNumberRequest(VersionNumberRequestPacket {}),
                        io,
                        Self::CONTROL_SEND_TIMEOUT,
                        Some(3),
                    );
                }
                ToThreadMessage::Abort => {
                    self.send_retrying(
                        "abort",
                        TxPackets::Abort(AbortPacket {}),
                        io,
                        Self::CONTROL_SEND_TIMEOUT,
                        Some(3),
                    );
                }
                ToThreadMessage::Answer(at, change) => self.held.push_back((at, change)),
                ToThreadMessage::ThresholdTableRequest(pkt) => {
                    self.send_retrying(
                        "threshold_table_request",
                        TxPackets::ThresholdTableRequest(pkt),
                        io,
                        Self::CONTROL_SEND_TIMEOUT,
                        None,
                    );
                    tracing::info!("Sent ThresholdTableRequest");
                }
            }
        }
    }

    pub fn context_loop(mut self, thread_handle: ThreadHandle, mut poll: Poll) {
        let mut events = Events::with_capacity(64);
        let mut io = IoBufs::new();
        let mut prev = PrevCommand::default();

        while thread_handle.should_live() {
            if let Err(e) = poll.poll(&mut events, None) {
                if e.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                tracing::error!(error = %e, "STMO poll error, breaking event loop");
                break;
            }

            for ev in events.iter() {
                match ev.token() {
                    TOK_SOCKET => {
                        self.drain_tx_errors();
                        self.pump_rx(&mut io);
                        // Answering can take most of a cycle when a send is
                        // being retried, so re-check for a newer status rather
                        // than waiting for the next wakeup to notice it.
                        let mut answered = 0;
                        while let Some((received_at, state)) = self.pending_status.take() {
                            // Changes the caller made before this status
                            // arrived must be in place before it is answered,
                            // including ones made during a retry above.
                            self.drain_driver(&mut io);
                            self.respond(received_at, &state, &mut io, &mut prev);
                            self.pump_rx(&mut io);
                            answered += 1;
                            if answered >= Self::MAX_RESPONSES_PER_WAKE {
                                break;
                            }
                        }

                        if self.last_command_position_request_time.elapsed()
                            >= Self::COMMAND_POSITION_RATE
                            && self.protocol_version != 0
                        {
                            self.send_retrying(
                                "command_position_request",
                                TxPackets::CommandPositionRequest(CommandPositionRequestPacket {}),
                                &mut io,
                                Duration::from_millis(2),
                                None,
                            );
                            self.last_command_position_request_time = Instant::now();
                        }
                    }

                    TOK_WAKER => self.drain_driver(&mut io),

                    _ => {}
                }
            }
        }

        // A stop queued by disconnect() races the death signal: join() stores
        // should_die before waking us, so the loop can exit without ever
        // draining it. Cover for that here rather than leave the controller
        // streaming.
        if self.protocol_version == 0 {
            tracing::info!("StreamMotionContext exiting (never started)");
            thread_handle.has_died();
            return;
        }
        let held_stop = self
            .held
            .iter()
            .any(|(_, change)| matches!(change, AnswerChange::Stop(_)));
        if !self.stop_sent || held_stop {
            self.send_retrying(
                "stop",
                TxPackets::Stop(StopPacket {}),
                &mut io,
                Self::CONTROL_SEND_TIMEOUT,
                None,
            );
        }
        tracing::info!("StreamMotionContext exited");
        thread_handle.has_died();
    }
}

/// The last motion command put on the wire, used to synthesize fillers that
/// hold the setpoint when the queue runs dry.
#[derive(Debug, Default)]
struct PrevCommand {
    packet: Option<MotionCommandPacket>,
    was_real: bool,
    fillers: u32,
}

impl PrevCommand {
    fn record(&mut self, cmd: MotionCommandPacket, real: bool) {
        self.packet = Some(cmd);
        self.was_real = real;
        if real {
            self.fillers = 0;
        } else {
            self.fillers += 1;
        }
    }
}

/// The socket and poller a runner thread takes over, set up on the caller so a
/// failure surfaces from `connect` and the waker exists before the thread does.
struct StmoIo {
    socket: MioUdpSocket,
    report_tx_errors: bool,
    poll: Poll,
    waker: Arc<Waker>,
}

impl StmoIo {
    fn new(
        socket: std::net::UdpSocket,
        options: &[SocketOption],
    ) -> Result<Self, GeneralThreadError> {
        let report_tx_errors = match sockets::report_errors(&socket, true) {
            Ok(()) => true,
            Err(e) if e.kind() == io::ErrorKind::Unsupported => false,
            Err(e) => {
                tracing::warn!(
                    error = %e,
                    "Could not enable IP_RECVERR; transmit drops will be invisible"
                );
                false
            }
        };
        let mut socket = MioUdpSocket::from_std(socket);
        let poll = Poll::new().map_err(|_| GeneralThreadError::FailedToCreatePoll)?;
        tuning::apply_epoll_busy_poll(DRIVER, &poll, options).map_err(GeneralThreadError::Io)?;
        poll.registry()
            .register(&mut socket, TOK_SOCKET, Interest::READABLE)
            .map_err(|_| GeneralThreadError::FailedSocketRegistry)?;
        let waker = Arc::new(
            Waker::new(poll.registry(), TOK_WAKER)
                .map_err(|_| GeneralThreadError::FailedWakerCreation)?,
        );
        Ok(Self {
            socket,
            report_tx_errors,
            poll,
            waker,
        })
    }
}

#[allow(clippy::too_many_arguments)]
fn stream_motion_runtime(
    thread_handle: ThreadHandle,
    io: StmoIo,
    thread: Vec<ThreadOption>,
    started: flume::Sender<io::Result<ReportSummary<ThreadOption>>>,
    to_driver: Sender<RxPackets>,
    to_driver_overflow: Receiver<RxPackets>,
    from_driver: CommandReceiver<ToThreadMessage>,
    itl: Arc<(Event, AtomicBool)>,
    send_last_command: bool,
    telemetry: Option<StmoTelemetry>,
    counters: Arc<StmoCounters>,
    err_flag: Arc<AtomicBool>,
    buffer_size_before_drain: u8,
) {
    let _tuning = match tuning::apply_thread(DRIVER, ThreadRole::Cyclic, &thread) {
        Ok(report) => {
            let _ = started.send(Ok(report.summary()));
            report
        }
        Err(e) => {
            let _ = started.send(Err(e));
            return;
        }
    };
    if let Some(sink) = &telemetry {
        sink.warmup();
    }

    tracing::debug!("Stream motion thread started, entering context loop");
    let StmoIo {
        socket,
        report_tx_errors,
        poll,
        ..
    } = io;

    let context = StreamMotionContext::new(
        from_driver,
        to_driver,
        to_driver_overflow,
        socket,
        itl,
        send_last_command,
        telemetry,
        counters,
        err_flag,
        report_tx_errors,
        buffer_size_before_drain,
    );
    context.context_loop(thread_handle, poll);
}

#[derive(Debug)]
struct StreamMotionConnection {
    thread_handle: ThreadHandle,
    to_thread: CommandSender<ToThreadMessage>,
    waker: Arc<Waker>,
    from_thread: Receiver<RxPackets>,
    is_started: bool,
    err_flag: Arc<AtomicBool>,
    itl: Arc<(Event, AtomicBool)>,
    tuning: TuningReport,
}

/// Driver for FANUC Stream Motion (STMO), a UDP protocol in which the controller
/// requests a position command every interpolation cycle (typically 8ms).
/// A dedicated I/O thread answers each cycle from a queue of motion commands;
/// dropping the driver disconnects, joining that thread.
#[cfg_attr(feature = "py", pyo3::pyclass(str))]
#[derive(Debug)]
pub struct StreamMotionDriver {
    remote_addr: IpAddr,
    send_last_command: bool,
    connection: Option<StreamMotionConnection>,
    cached_movement_limits: Option<JointMovementLimits>,
    rx_storage: RxStorage,
    telemetry: Option<StmoTelemetry>,
    buffer_size_before_drain: u8,
    counters: Arc<StmoCounters>,
}

/// Commands the controller queues before it faults on overflow.
pub const BUFFER_CAPACITY: u8 = crate::stmo::buffer::CAPACITY;

/// Stops a [`StreamMotionDriver`]'s stream from any thread; see
/// [`StreamMotionDriver::stopper`]. The stop answers the next status, every
/// queued command is dropped with its handle resolved, and each later status
/// is answered with the stop again until the next start.
#[derive(Clone)]
pub struct StmoStopper {
    to_thread: CommandSender<ToThreadMessage>,
    waker: Arc<Waker>,
}

impl std::fmt::Debug for StmoStopper {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StmoStopper").finish_non_exhaustive()
    }
}

impl StmoStopper {
    /// Queues the stop and wakes the I/O thread. Never blocks.
    pub fn stop(&self) {
        let _ = self.to_thread.send(ToThreadMessage::Answer(
            Instant::now(),
            AnswerChange::Stop(StopPacket {}),
        ));
        let _ = self.waker.wake();
    }
}

impl StreamMotionDriver {
    #[inline]
    fn send_packet(&self, tx: ToThreadMessage) {
        if let Some(conn) = &self.connection {
            if let Err(e) = conn.to_thread.send(tx) {
                tracing::error!(error = %e, "Error sending packet to thread");
            }
            let _ = conn.thread_handle.wake();
        }
    }

    #[inline]
    fn send_change(&self, change: AnswerChange) {
        self.send_packet(ToThreadMessage::Answer(Instant::now(), change));
    }

    fn store(&mut self, pkt: RxPackets) {
        match pkt {
            RxPackets::RobotStatus(state) => self.rx_storage.status.push_back(state),
            RxPackets::ThresholdTableResponse(threshold) => {
                self.rx_storage.threshold_table.push_back(threshold)
            }
            RxPackets::CommandPositionResponse(cmd_pos) => {
                self.rx_storage.command_position.push_back(cmd_pos)
            }
            _ => {}
        }
    }

    /// The most recent stored status. Older ones are dropped with it, since
    /// answering one of them would reach the controller after a newer cycle.
    fn take_newest_status(&mut self) -> Option<RobotStatusPacket> {
        let newest = self.rx_storage.status.pop_back();
        self.rx_storage.status.clear();
        newest
    }

    /// Drops every status received so far.
    fn discard_statuses(&mut self) {
        self.refresh();
        self.rx_storage.status.clear();
    }

    /// Resolves to the first status the I/O thread receives strictly after
    /// this call. Statuses already received, whether stored by
    /// [`refresh`](Self::refresh) or still queued, are discarded and never
    /// returned.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] if there is no connection or the
    /// I/O thread exits first.
    pub fn next_status(
        &mut self,
    ) -> impl Future<Output = Result<RobotStatusPacket, StreamMotionError>> + '_ {
        self.discard_statuses();
        async move {
            loop {
                if let Some(state) = self.rx_storage.status.pop_front() {
                    return Ok(state);
                }
                let rx = match &self.connection {
                    Some(conn) => conn.from_thread.clone(),
                    None => return Err(StreamMotionError::NotConnected),
                };
                match rx.recv_async().await {
                    Ok(pkt) => {
                        self.store(pkt);
                        self.rx_storage.prune();
                    }
                    Err(_) => return Err(StreamMotionError::NotConnected),
                }
            }
        }
    }

    /// Blocking form of [`next_status`](Self::next_status): the first status
    /// received strictly after this call, or `None` once `timeout` passes.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] if there is no connection or the
    /// I/O thread exits first.
    pub fn recv_status_timeout(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<RobotStatusPacket>, StreamMotionError> {
        self.discard_statuses();
        let rx = match &self.connection {
            Some(conn) => conn.from_thread.clone(),
            None => return Err(StreamMotionError::NotConnected),
        };
        let deadline = Instant::now().checked_add(timeout);
        loop {
            let res = match deadline {
                Some(end) => rx.recv_deadline(end).map_err(|e| match e {
                    flume::RecvTimeoutError::Timeout => None,
                    flume::RecvTimeoutError::Disconnected => Some(()),
                }),
                None => rx.recv().map_err(|_| Some(())),
            };
            match res {
                Ok(pkt) => {
                    self.store(pkt);
                    if let Some(state) = self.rx_storage.status.pop_front() {
                        return Ok(Some(state));
                    }
                }
                Err(None) => return Ok(None),
                Err(Some(())) => return Err(StreamMotionError::NotConnected),
            }
        }
    }

    /// Sets a `read_io` request carried by every hold filler the I/O thread
    /// sends, until cleared with `None`: `(type, index, mask)`.
    pub fn set_hold_read_io(&mut self, req: Option<(IoType, u16, u16)>) {
        self.send_change(AnswerChange::HoldReadIo(req));
    }

    /// Queues motion commands like [`command_motion`](Self::command_motion).
    /// `more_follows` says another batch continues this motion: a hold filler
    /// sent after this batch runs out is then counted as a mid-stream filler,
    /// meaning the caller fell behind the controller.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] or [`StreamMotionError::NotStarted`] if
    /// [`connect`](Self::connect) and [`start`](Self::start) have not succeeded.
    pub fn command_motion_with(
        &mut self,
        mut motions: Vec<MotionCommandPacket>,
        more_follows: bool,
    ) -> DriverResult<StmoHandle> {
        if self.connection.is_none() {
            return Err(StreamMotionError::NotConnected).map_err(Into::into);
        }
        if !self.is_started() {
            return Err(StreamMotionError::NotStarted).map_err(Into::into);
        }
        let handle = StmoHandle::new();
        if motions.is_empty() {
            handle.set();
            return Ok(handle);
        }
        motions.reverse();
        self.send_change(AnswerChange::Motion {
            cmds: MaybeMany::Many(motions),
            handle: Some(handle.clone()),
            more_follows,
        });
        self.refresh();
        Ok(handle)
    }

    /// Binds a local UDP socket to the controller's Stream Motion port (60015)
    /// and spawns the I/O thread. No-op if already connected.
    ///
    /// `thread` is applied by the I/O thread to itself before it answers the
    /// first cycle. That thread is the hard real-time loop the controller
    /// expects an answer from every interpolation cycle, so every
    /// [`ThreadOption`] is accepted. Process-wide settings (memory locking,
    /// `cpu_dma_latency`, Windows priority class and timer resolution) are
    /// the application's to make with
    /// [`ProcessOption::apply_all`](fast_talker::options::ProcessOption::apply_all).
    ///
    /// `socket` is applied to the UDP socket before it is bound. It both
    /// sends and receives every cycle, so every [`SocketOption`] is accepted.
    /// On Linux 6.9+ `LinuxBusyPoll`, `LinuxPreferBusyPoll` and
    /// `LinuxBusyPollBudget` also set the busy polling of the poll the I/O
    /// thread waits in, so it spins for the next status instead of sleeping
    /// until the interrupt; an older kernel keeps the socket's own busy
    /// polling and logs a warning.
    ///
    /// Options for another platform, or that this platform cannot do, are
    /// skipped with a warning, as are options the platform applied with a
    /// different value (a buffer capped by `net.core.rmem_max`, say);
    /// [`tuning_report`](Self::tuning_report) lists them.
    ///
    /// # Errors
    /// [`StreamMotionError::InvalidOption`] for an option this driver does not
    /// accept; I/O failure binding or connecting the socket, applying an
    /// option, or spawning the I/O thread.
    pub fn connect(
        &mut self,
        thread: &[ThreadOption],
        socket: &[SocketOption],
    ) -> DriverResult<()> {
        tracing::info!(addr = %self.remote_addr, "Attempting to connect StreamMotionDriver");
        if let Some(conn) = &self.connection
            && conn.thread_handle.is_alive()
        {
            return Ok(());
        }
        tuning::check_thread(DRIVER, ThreadRole::Cyclic, thread)
            .map_err(StreamMotionError::from)?;
        tuning::check_socket(DRIVER, SocketRole::UdpCyclic, socket)
            .map_err(StreamMotionError::from)?;
        let port = openport::pick_unused_port(57000..60000).unwrap_or(60000);
        let local_addr = SocketAddrV4::new(Ipv4Addr::new(0, 0, 0, 0), port);
        let (udp, socket_report) =
            tuning::bind_udp(DRIVER, SocketRole::UdpCyclic, local_addr.into(), socket)
                .map_err(StreamMotionError::from)?;
        udp.connect(SocketAddr::new(self.remote_addr, 60015))
            .map_err(StreamMotionError::from)?;
        udp.set_nonblocking(true).map_err(StreamMotionError::from)?;

        let io = StmoIo::new(udp, socket).map_err(|e| StreamMotionError::Other(e.to_string()))?;
        let waker = io.waker.clone();

        // Commands reach the I/O thread through a lock-free queue, so taking
        // one never waits on a lock a lower-priority sender holds.
        let (to_thread, from_driver) = crossbeam_channel::unbounded();
        let (to_driver, from_thread) = flume::bounded(TO_DRIVER_CAPACITY);
        let to_driver_overflow = from_thread.clone();
        let (started_tx, started_rx) = flume::bounded(1);

        let mut thread_handle = ThreadHandle::new();
        thread_handle.set_waker_mio(io.waker.clone());
        let thread_handle_mv = thread_handle.to_pass_in();

        let local_err_flag = Arc::new(AtomicBool::new(false));
        let thread_err_flag = local_err_flag.clone();

        let itl = Arc::new((Event::new(), AtomicBool::new(false)));
        let thread_itl = itl.clone();

        let send_last_command = self.send_last_command;
        let telemetry = self.telemetry.clone();

        let thread_counters = self.counters.clone();
        let buffer_size_before_drain = self.buffer_size_before_drain;
        let thread_options = thread.to_vec();

        let worker = std::thread::Builder::new()
            .name("fanuc-stmo-runner".to_string())
            .spawn(move || {
                stream_motion_runtime(
                    thread_handle_mv,
                    io,
                    thread_options,
                    started_tx,
                    to_driver,
                    to_driver_overflow,
                    from_driver,
                    thread_itl,
                    send_last_command,
                    telemetry,
                    thread_counters,
                    thread_err_flag,
                    buffer_size_before_drain,
                );
            })
            .map_err(StreamMotionError::from)?;
        thread_handle.set_handle(worker);
        let thread_report = match started_rx.recv() {
            Ok(Ok(report)) => report,
            Ok(Err(e)) => return Err(StreamMotionError::from(e).into()),
            Err(_) => {
                return Err(StreamMotionError::Other(
                    "STMO I/O thread exited during startup".to_string(),
                )
                .into());
            }
        };

        self.rx_storage.clear();
        self.connection = Some(StreamMotionConnection {
            thread_handle,
            to_thread,
            waker,
            from_thread,
            is_started: false,
            err_flag: local_err_flag,
            itl,
            tuning: TuningReport {
                thread: thread_report,
                socket: socket_report.summary(),
            },
        });

        tracing::info!(addr = %self.remote_addr, "StreamMotionDriver connected");

        Ok(())
    }

    /// A handle that stops this connection's stream from any thread, as
    /// [`stop`](Self::stop) does: for an estop raised elsewhere, which must not
    /// wait for the thread that owns the driver. `None` while disconnected; a
    /// stopper outlives a reconnect but stops nothing after it.
    pub fn stopper(&self) -> Option<StmoStopper> {
        let conn = self.connection.as_ref()?;
        Some(StmoStopper {
            to_thread: conn.to_thread.clone(),
            waker: conn.waker.clone(),
        })
    }

    /// A handle on this driver's cumulative [`StmoStats`], shareable across
    /// threads.
    pub fn stats_handle(&self) -> StmoStatsHandle {
        StmoStatsHandle(self.counters.clone())
    }
}

#[cfg(feature = "py")]
type DriverResult<T> = pyo3::PyResult<T>;
#[cfg(not(feature = "py"))]
type DriverResult<T> = Result<T, StreamMotionError>;

#[cfg_mixin(feature = "py")]
#[cfg_attr(feature = "py", pyo3::pymethods)]
impl StreamMotionDriver {
    /// Creates a driver targeting the controller at `addr`.
    ///
    /// `buffer_size_before_drain` must match the controller's `$STMO.$START_MOVE`:
    /// how many commands it queues before it begins executing them. The driver
    /// mirrors that queue to decide how many commands may go out at once and
    /// how long a blocked send may be retried before the robot runs out of
    /// motion, so a value that disagrees with the controller costs resilience
    /// in both directions — too low and the driver abandons a stalled send
    /// while the robot still had motion buffered, too high and it keeps
    /// retrying past the point the robot has already faulted. Clamped to
    /// `1..=`[`BUFFER_CAPACITY`].
    ///
    /// `send_last_command` sets the last-command flag on filler packets, ending
    /// the stream once the command queue runs dry instead of holding position
    /// indefinitely.
    ///
    /// # Errors
    /// `addr` is not a valid IP address.
    #[cfg(on)]
    #[on(pyo3(signature = (addr, buffer_size_before_drain, send_last_command = false)))]
    #[on(new)]
    pub fn new(
        addr: Bound<PyAny>,
        buffer_size_before_drain: u8,
        send_last_command: bool,
    ) -> DriverResult<Self> {
        let addr = addr.extract::<IpAddr>()?;

        Ok(Self {
            remote_addr: addr,
            send_last_command,
            connection: None,
            cached_movement_limits: None,
            rx_storage: RxStorage::new(),
            telemetry: None,
            buffer_size_before_drain: buffer_size_before_drain.clamp(1, BUFFER_CAPACITY),
            counters: Arc::default(),
        })
    }

    /// Creates a driver targeting the controller at `remote_addr`.
    ///
    /// `buffer_size_before_drain` must match the controller's `$STMO.$START_MOVE`:
    /// how many commands it queues before it begins executing them. The driver
    /// mirrors that queue to decide how many commands may go out at once and
    /// how long a blocked send may be retried before the robot runs out of
    /// motion, so a value that disagrees with the controller costs resilience
    /// in both directions — too low and the driver abandons a stalled send
    /// while the robot still had motion buffered, too high and it keeps
    /// retrying past the point the robot has already faulted. Clamped to
    /// `1..=`[`BUFFER_CAPACITY`].
    ///
    /// `send_last_command` sets the last-command flag on filler packets, ending
    /// the stream once the command queue runs dry instead of holding position
    /// indefinitely.
    #[cfg(off)]
    pub fn new<T: Into<IpAddr>>(
        remote_addr: T,
        buffer_size_before_drain: u8,
        send_last_command: bool,
    ) -> Self {
        let remote_addr = remote_addr.into();
        Self {
            remote_addr,
            send_last_command,
            connection: None,
            cached_movement_limits: None,
            rx_storage: RxStorage::new(),
            telemetry: None,
            buffer_size_before_drain: buffer_size_before_drain.clamp(1, BUFFER_CAPACITY),
            counters: Arc::default(),
        }
    }

    /// Like [`new`](Self::new), with a telemetry sink observing every packet on
    /// the wire, from every connection this driver makes.
    #[cfg(off)]
    pub fn new_with_telemetry<T: Into<IpAddr>, S: TelemetrySink<TxPackets, RxPackets>>(
        remote_addr: T,
        buffer_size_before_drain: u8,
        send_last_command: bool,
        telemetry: S,
    ) -> Self {
        let mut driver = Self::new(remote_addr, buffer_size_before_drain, send_last_command);
        driver.telemetry = Some(Arc::new(telemetry));
        driver
    }

    /// Returns the controller's IP address as a string.
    #[on(pyo3(signature = ()))]
    pub fn get_remote_addr(&self) -> String {
        self.remote_addr.to_string()
    }

    /// Drains packets received by the I/O thread into the driver's internal buffers.
    pub fn refresh(&mut self) {
        let connection = match &self.connection {
            Some(c) => c,
            None => return,
        };
        let rx = connection.from_thread.clone();
        while let Ok(pkt) = rx.try_recv() {
            self.store(pkt);
        }
        self.rx_storage.prune();
    }

    /// Queues motion commands; the I/O thread sends one per controller cycle.
    /// The returned handle is set once the whole batch has been sent.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] or [`StreamMotionError::NotStarted`] if
    /// [`connect`](Self::connect) and [`start`](Self::start) have not succeeded.
    pub fn command_motion(
        &mut self,
        motions: Vec<MotionCommandPacket>,
    ) -> DriverResult<StmoHandle> {
        self.command_motion_with(motions, false)
    }

    pub(crate) fn command_motion_single(
        &mut self,
        motion: MotionCommandPacket,
    ) -> DriverResult<()> {
        if self.connection.is_none() {
            return Err(StreamMotionError::NotConnected).map_err(Into::into);
        }
        if !self.is_started() {
            return Err(StreamMotionError::NotStarted).map_err(Into::into);
        }
        self.send_change(AnswerChange::Motion {
            cmds: MaybeMany::One(motion),
            handle: None,
            more_follows: false,
        });
        self.refresh();
        Ok(())
    }

    /// Sends a stop packet, halting the stream on the controller side.
    pub fn stop(&mut self) {
        self.send_change(AnswerChange::Stop(StopPacket {}));
        self.refresh();
    }

    /// Sends an abort packet ([`AbortPacket`]) straight away, outside the status exchange.
    pub fn abort(&mut self) {
        self.send_packet(ToThreadMessage::Abort);
        self.refresh();
    }

    /// What the current connection's thread and socket options did, or `None`
    /// while disconnected.
    #[cfg(off)]
    pub fn tuning_report(&self) -> Option<TuningReport> {
        self.connection.as_ref().map(|c| c.tuning.clone())
    }

    /// What the current connection's thread and socket options did, as
    /// `{"thread": report, "socket": report}`, or `None` while disconnected.
    #[cfg(on)]
    pub fn tuning_report(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        use pyo3::IntoPyObjectExt;
        self.connection.as_ref().map(|c| &c.tuning).into_py_any(py)
    }

    /// I/O health counters, cumulative across every connection this driver
    /// has made. Non-zero `send_failures` or `tx_errors` mean commands did not
    /// reach the wire; non-zero `missed_status_cycles` means the controller's
    /// side of the exchange dropped.
    pub fn stats(&self) -> StmoStats {
        self.counters.snapshot()
    }

    /// Returns `true` if the I/O thread exited with an error, or if sends have
    /// failed for several consecutive interpolation cycles.
    pub fn has_connection_errored(&self) -> bool {
        if let Some(conn) = &self.connection {
            conn.err_flag.load(std::sync::atomic::Ordering::SeqCst)
        } else {
            false
        }
    }

    /// Returns `true` if the I/O thread is alive.
    pub fn is_connected(&self) -> bool {
        if let Some(conn) = &self.connection {
            conn.thread_handle.is_alive()
        } else {
            false
        }
    }

    /// Returns `true` once [`start`](Self::start) has completed on the current connection.
    pub fn is_started(&self) -> bool {
        if let Some(conn) = &self.connection {
            conn.is_started
        } else {
            false
        }
    }

    /// Drains and returns all buffered robot status packets.
    pub fn pull_states(&mut self) -> Vec<RobotStatusPacket> {
        self.refresh();
        self.rx_storage.status.drain(..).collect()
    }

    /// Drains and returns all buffered command position packets.
    pub fn pull_command_positions(&mut self) -> Vec<CommandPositionResponsePacket> {
        self.refresh();
        self.rx_storage.command_position.drain(..).collect()
    }
}

impl StreamMotionDriver {
    /// Sends the standard start packet and waits for the controller's version response.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] if [`connect`](Self::connect) has not succeeded;
    /// [`StreamMotionError::Timeout`] if no version response arrives within `timeout_secs`.
    pub fn start(&mut self, timeout_secs: f32) -> DriverResult<()> {
        self.start_with(StartMode::Standard, timeout_secs)
    }

    /// Like [`start`](Self::start), beginning the stream with the start packet `mode` selects.
    ///
    /// # Errors
    /// As [`start`](Self::start).
    pub fn start_with(&mut self, mode: StartMode, timeout_secs: f32) -> DriverResult<()> {
        let timeout = Duration::from_secs_f32(timeout_secs);
        if let Some(conn) = &self.connection {
            self.send_packet(ToThreadMessage::Start(mode));
            let start_time = Instant::now();
            let end_time = start_time + timeout;
            let mut started = false;
            while start_time.elapsed() < timeout {
                let remaining = end_time.saturating_duration_since(Instant::now());
                if let Ok(RxPackets::VersionNumberResponse(_)) =
                    conn.from_thread.recv_timeout(remaining)
                {
                    started = true;
                    break;
                }
            }
            if !started {
                tracing::error!(
                    timeout_secs = timeout.as_secs_f32(),
                    "STMO start timed out waiting for version response"
                );
                Err(StreamMotionError::Timeout)?;
            }
        } else {
            Err(StreamMotionError::NotConnected)?;
        };
        if let Some(conn) = &mut self.connection {
            conn.is_started = true;
        }
        tracing::info!(addr = %self.remote_addr, "StreamMotionDriver started");
        Ok(())
    }

    /// Stops the stream and joins the I/O thread, blocking until it exits.
    /// Called automatically on drop.
    pub fn disconnect(&mut self) {
        if let Some(conn) = self.connection.take() {
            tracing::info!(addr = %self.remote_addr, "StreamMotionDriver disconnecting");
            let _ = conn.to_thread.send(ToThreadMessage::Answer(
                Instant::now(),
                AnswerChange::Stop(StopPacket {}),
            ));
            let _ = conn.thread_handle.wake();
            conn.thread_handle.join();
            tracing::info!(addr = %self.remote_addr, "StreamMotionDriver disconnected");
        }
        self.rx_storage.clear();
    }

    /// Requests the per-axis velocity, acceleration, and jerk threshold tables, blocking
    /// until all are received. `extra_axis` is the number of axes beyond the standard six.
    /// Results are cached after the first successful fetch.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] or [`StreamMotionError::NotStarted`] before
    /// [`connect`](Self::connect) and [`start`](Self::start), or if the connection drops
    /// mid-fetch; [`StreamMotionError::JointDataSizeError`] if `extra_axis > 3`.
    #[allow(clippy::needless_range_loop)]
    pub fn fetch_movement_limits(&mut self, extra_axis: u8) -> DriverResult<JointMovementLimits> {
        if !self.is_connected() {
            return Err(StreamMotionError::NotConnected).map_err(Into::into);
        }
        if !self.is_started() {
            return Err(StreamMotionError::NotStarted).map_err(Into::into);
        }
        if let Some(cached) = self.cached_movement_limits {
            return Ok(cached);
        }
        if extra_axis > 3 {
            return Err(StreamMotionError::JointDataSizeError(JointDataSizeError(9)))
                .map_err(Into::into);
        }

        let axis_cnt = 6 + extra_axis as usize;

        let mut seen = vec![[false; 3]; axis_cnt];
        let mut limits = JointMovementLimits::default();

        let mut last_send: Option<Instant> = None;

        let all_filled = |seen: &Vec<[bool; 3]>| seen.iter().flatten().all(|&b| b);

        while !all_filled(&seen) && self.is_connected() {
            if last_send.is_none_or(|t| t.elapsed() >= Duration::from_millis(48)) {
                for joint_idx in 0..axis_cnt {
                    for deriv_idx in 0..3 {
                        if !seen[joint_idx][deriv_idx] {
                            let req = ThresholdTableRequestPacket::try_from((
                                joint_idx as u32 + 1,
                                deriv_idx as u32,
                            ));
                            match req {
                                Ok(r) => {
                                    self.send_packet(ToThreadMessage::ThresholdTableRequest(r))
                                }
                                Err(e) => tracing::error!(
                                    error = ?e,
                                    "Invalid ThresholdTableRequestPacket parameters"
                                ),
                            }
                            std::thread::sleep(Duration::from_millis(24));
                        }
                    }
                }
                last_send = Some(Instant::now());
            }

            self.refresh();

            while let Some(pkt) = self.rx_storage.threshold_table.pop_front() {
                tracing::debug!(
                    axis = pkt.axis_number,
                    limit_type = pkt.limit_type,
                    vmax = pkt.vmax,
                    "Received movement limit"
                );
                let axis = pkt.axis_number as usize - 1;
                let deriv = pkt.limit_type as usize;

                if axis < axis_cnt && deriv < 3 && !seen[axis][deriv] {
                    let entry = &mut limits.joints[axis];

                    // set vmax once (first response wins)
                    if limits.vmax == 0 {
                        limits.vmax = pkt.vmax;
                    }

                    let cons = AxisMotionConstraint {
                        no_payload: pkt.no_payload,
                        max_payload: pkt.max_payload,
                    };

                    if entry.is_none() {
                        *entry = Some(JointMovementLimit::default());
                    }

                    if let Some(entry) = entry {
                        match deriv {
                            0 => entry.velocity = cons,
                            1 => entry.acceleration = cons,
                            2 => entry.jerk = cons,
                            _ => {}
                        }
                    }
                    seen[axis][deriv] = true;
                }
            }

            if all_filled(&seen) {
                break;
            }
            std::thread::sleep(Duration::from_millis(25));
        }

        if self.is_connected() && all_filled(&seen) {
            self.cached_movement_limits = Some(limits);
            Ok(limits)
        } else {
            Err(StreamMotionError::NotConnected).map_err(Into::into)
        }
    }

    /// Blocks until a command position packet arrives, or returns `None` after `timeout_secs`.
    pub fn wait_for_command_position(
        &mut self,
        timeout_secs: f64,
    ) -> Option<CommandPositionResponsePacket> {
        let timeout = Duration::try_from_secs_f64(timeout_secs).unwrap_or(Duration::MAX);
        let start = Instant::now();
        while start.elapsed() < timeout {
            self.refresh();
            if let Some(pkt) = self.rx_storage.command_position.pop_front() {
                return Some(pkt);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        None
    }
}

impl Drop for StreamMotionDriver {
    fn drop(&mut self) {
        self.disconnect();
    }
}

impl std::fmt::Display for StreamMotionDriver {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let opening = if cfg!(feature = "py") { "(" } else { "{" };
        let closing = if cfg!(feature = "py") { ")" } else { "}" };
        write!(
            f,
            "StreamMotionDriver{}remote_addr: {}, connected: {}{}",
            opening,
            self.remote_addr,
            self.is_connected(),
            closing
        )
    }
}

/// A cycle-by-cycle control session: suspends the I/O thread's automatic filler
/// replies so the caller can answer each robot status with [`send_command`](Self::send_command).
/// Filler replies resume on drop.
#[derive(Debug)]
pub struct StmoControlLoop<'a> {
    driver: &'a mut StreamMotionDriver,
}

impl<'a> StmoControlLoop<'a> {
    /// Begins a control session on the given driver.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] if the driver has no live connection.
    pub fn try_new(driver: &'a mut StreamMotionDriver) -> Result<Self, StreamMotionError> {
        if driver.set_control_loop(true) {
            Ok(Self { driver })
        } else {
            Err(StreamMotionError::NotConnected)
        }
    }

    /// Blocks until the next robot status packet arrives.
    ///
    /// # Errors
    /// [`StreamMotionError::Timeout`] if no status arrives within `timeout`;
    /// [`StreamMotionError::NotConnected`] or [`StreamMotionError::NotStarted`]
    /// if the connection or session is gone.
    pub fn wait_for_status(
        &mut self,
        timeout: Duration,
    ) -> Result<RobotStatusPacket, StreamMotionError> {
        // Register the listener and verify ITL state before draining pending
        // packets — otherwise a status that arrives between refresh() and
        // listen() fires notify() with no listeners and is silently lost.
        let listener = match &self.driver.connection {
            Some(cnx) => {
                if !cnx.itl.1.load(Ordering::SeqCst) {
                    return Err(StreamMotionError::NotStarted);
                }
                cnx.itl.0.listen()
            }
            None => return Err(StreamMotionError::NotConnected),
        };
        self.driver.refresh();
        if let Some(pkt) = self.driver.take_newest_status() {
            return Ok(pkt);
        }
        if listener.wait_timeout(timeout).is_some() {
            self.driver.refresh();
            if let Some(pkt) = self.driver.take_newest_status() {
                return Ok(pkt);
            }
        }
        Err(StreamMotionError::Timeout)
    }

    /// Sends a single motion command in reply to the most recent status.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] or [`StreamMotionError::NotStarted`] if the
    /// driver is no longer connected and started.
    #[inline]
    pub fn send_command(&mut self, motion: MotionCommandPacket) -> DriverResult<()> {
        self.driver
            .command_motion_single(motion)
            .map_err(Into::into)
    }
}

impl Drop for StmoControlLoop<'_> {
    fn drop(&mut self) {
        self.driver.set_control_loop(false);
    }
}

impl StreamMotionDriver {
    /// Switches the I/O thread's automatic replies off (`true`) or back on.
    /// Returns `false` when there is no connection.
    fn set_control_loop(&mut self, on: bool) -> bool {
        let Some(cnx) = &self.connection else {
            return false;
        };
        cnx.itl.1.store(on, Ordering::SeqCst);
        self.send_change(AnswerChange::ControlLoop(on));
        true
    }

    /// Begins an [`StmoControlLoop`] session on this driver.
    ///
    /// # Errors
    /// [`StreamMotionError::NotConnected`] if the driver has no live connection.
    pub fn control_loop(&mut self) -> Result<StmoControlLoop<'_>, StreamMotionError> {
        StmoControlLoop::try_new(self)
    }
}

/// Python bindings for the STMO driver.
#[cfg(feature = "py")]
pub mod py {
    use crate::stmo::types::JointMovementLimit;

    use super::*;

    /// Python context-manager counterpart of [`StmoControlLoop`].
    #[derive(Debug)]
    #[pyclass(name = "StmoControlLoop")]
    pub struct PyStmoControlLoop {
        inner: Py<StreamMotionDriver>,
    }

    #[pymethods]
    impl PyStmoControlLoop {
        fn __enter__<'p>(slf: PyRef<'p, Self>, py: Python<'p>) -> PyResult<PyRef<'p, Self>> {
            if !slf.inner.borrow_mut(py).set_control_loop(true) {
                return Err(StreamMotionError::NotConnected.into());
            }
            Ok(slf)
        }

        fn __exit__<'a>(
            &mut self,
            py: Python<'a>,
            _exc_type: Bound<'a, PyAny>,
            _exc_value: Bound<'a, PyAny>,
            _traceback: Bound<'a, PyAny>,
        ) -> PyResult<()> {
            self.inner.borrow_mut(py).set_control_loop(false);
            Ok(())
        }

        /// Blocks (GIL released) until the next robot status packet arrives.
        ///
        /// # Errors
        /// Timeout if no status arrives within `timeout_secs`; not-connected or
        /// not-started if the connection or session is gone.
        pub fn wait_for_status(
            &mut self,
            py: Python<'_>,
            timeout_secs: f32,
        ) -> PyResult<RobotStatusPacket> {
            let timeout = Duration::from_secs_f32(timeout_secs);

            // Clone the shared itl Arc and register the listener BEFORE
            // refresh()/drain — otherwise a status that arrives between
            // refresh() and listen() fires notify() with no listeners and is
            // silently lost (event_listener doesn't buffer for unsubscribed
            // listeners). The borrow is also dropped before blocking so other
            // stmo_driver methods can run during the timeout window.
            let listener = {
                let driver = self.inner.borrow(py);
                match &driver.connection {
                    Some(cnx) => {
                        if !cnx.itl.1.load(Ordering::SeqCst) {
                            return Err(StreamMotionError::NotStarted.into());
                        }
                        cnx.itl.0.listen()
                    }
                    None => return Err(StreamMotionError::NotConnected.into()),
                }
            };

            // Drain any status that arrived before we registered the listener.
            {
                let mut driver = self.inner.borrow_mut(py);
                driver.refresh();
                if let Some(pkt) = driver.take_newest_status() {
                    return Ok(pkt);
                }
            }

            // Wait for the next status notification with the GIL released so
            // other Python threads (and other stmo_driver methods) can run.
            let woke = py.detach(|| listener.wait_timeout(timeout).is_some());

            if woke {
                let mut driver = self.inner.borrow_mut(py);
                driver.refresh();
                if let Some(pkt) = driver.take_newest_status() {
                    return Ok(pkt);
                }
            }
            Err(StreamMotionError::Timeout.into())
        }

        /// Sends a single motion command in reply to the most recent status.
        ///
        /// # Errors
        /// Not-connected or not-started if used outside an entered context manager.
        pub fn send_command(
            &mut self,
            py: Python<'_>,
            motion: MotionCommandPacket,
        ) -> PyResult<()> {
            let mut driver = self.inner.borrow_mut(py);
            if let Some(cnx) = &mut driver.connection {
                if !cnx.itl.1.load(Ordering::SeqCst) {
                    return Err(StreamMotionError::NotStarted.into());
                }
                driver.command_motion_single(motion)
            } else {
                Err(StreamMotionError::NotConnected.into())
            }
        }
    }

    #[pymethods]
    impl StreamMotionDriver {
        /// Binds the local UDP socket and spawns the I/O thread; see
        /// [`StreamMotionDriver::connect`].
        #[pyo3(name = "connect", signature = (thread = None, socket = None))]
        pub fn py_connect(
            &mut self,
            thread: Option<fast_talker::py::ThreadOptions>,
            socket: Option<fast_talker::py::SocketOptions>,
        ) -> PyResult<()> {
            self.connect(&thread.unwrap_or_default(), &socket.unwrap_or_default())
        }

        /// Sends the start packet of type `packet_type` (0, 100 or 200; `option`
        /// is the payload of type 100) and waits for the controller's version
        /// response; see [`StreamMotionDriver::start_with`].
        #[pyo3(name = "start", signature = (timeout_secs = 2.0, packet_type = 0, option = 0))]
        pub fn py_start(
            &mut self,
            py: Python<'_>,
            timeout_secs: f32,
            packet_type: u32,
            option: u32,
        ) -> PyResult<()> {
            let mode = match packet_type {
                0 => StartMode::Standard,
                100 => StartMode::Option(option),
                200 => StartMode::Axis,
                other => {
                    return Err(pyo3::exceptions::PyValueError::new_err(format!(
                        "start packet_type must be 0, 100 or 200, got {other}"
                    )));
                }
            };
            py.detach(|| self.start_with(mode, timeout_secs))
        }

        /// Stops the stream and joins the I/O thread; see
        /// [`StreamMotionDriver::disconnect`].
        #[pyo3(name = "disconnect")]
        pub fn py_disconnect(&mut self, py: Python<'_>) {
            py.detach(|| self.disconnect());
        }

        /// Fetches the per-axis threshold tables; see
        /// [`StreamMotionDriver::fetch_movement_limits`].
        #[pyo3(name = "fetch_movement_limits", signature = (extra_axis = 0))]
        pub fn py_fetch_movement_limits(
            &mut self,
            py: Python<'_>,
            extra_axis: u8,
        ) -> PyResult<JointMovementLimits> {
            py.detach(|| self.fetch_movement_limits(extra_axis))
        }

        /// Blocks until a command position packet arrives; see
        /// [`StreamMotionDriver::wait_for_command_position`].
        #[pyo3(name = "wait_for_command_position", signature = (timeout_secs = 0.2))]
        pub fn py_wait_for_command_position(
            &mut self,
            py: Python<'_>,
            timeout_secs: f64,
        ) -> Option<CommandPositionResponsePacket> {
            py.detach(|| self.wait_for_command_position(timeout_secs))
        }

        /// Returns a control-loop context manager for this driver.
        #[pyo3(name = "control_loop")]
        pub fn py_control_loop(slf: Bound<'_, StreamMotionDriver>) -> PyResult<PyStmoControlLoop> {
            Ok(PyStmoControlLoop {
                inner: slf.unbind(),
            })
        }
    }

    /// Registers the STMO driver classes on the given Python module.
    pub fn register(parent_module: &Bound<'_, PyModule>) -> PyResult<()> {
        parent_module.add_class::<AxisMotionConstraint>()?;
        parent_module.add_class::<JointMovementLimit>()?;
        parent_module.add_class::<JointMovementLimits>()?;
        parent_module.add_class::<StmoStats>()?;
        parent_module.add_class::<StreamMotionDriver>()?;
        parent_module.add_class::<PyStmoControlLoop>()?;

        Ok(())
    }
}
