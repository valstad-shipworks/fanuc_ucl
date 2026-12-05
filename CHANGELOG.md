# Changelog

## Unreleased

### Added

- Stream Motion packets for the controller's alternate start types and its
  abort type: `StartOptionPacket` (100, carries an `option` word),
  `StartAxisPacket` (200) and `AbortPacket` (-1), with `TxPackets` variants
  for each.
- `StartMode` and `StreamMotionDriver::start_with` pick which start packet
  begins the stream; `start` still sends type 0. In Python, `start` takes
  `packet_type` (0, 100 or 200) and `option`.
- `StreamMotionDriver::abort` sends an abort packet straight away.

## 2.2.0 — 2026-11-06

Lets a Stream Motion stream be stopped from any thread, and makes a stop
stick.

### Added

- `StreamMotionDriver::stopper` returns a `StmoStopper`, a cloneable handle
  whose `stop` queues a stop and wakes the runner without blocking or needing
  the driver: for an estop raised on another thread.
- `StmoStats::statuses_received` counts status packets from the controller.
  A caller can watch it to tell a controller that stopped answering.
- `StmoStats::repeated_stops` counts statuses answered with a repeated stop.

### Fixes

- A stop drops every queued motion command and resolves its handle, so
  nothing queued before the stop is sent after a later start.
- After a stop the runner answers every later status with the stop again
  until the next start, so a controller that missed the stop packet is still
  stopped.
- A run of stale statuses, or of cycles withheld on a full controller
  buffer, is logged once at its start and once at its end instead of on every
  cycle, so a bad link no longer makes the runner log each cycle.

## 2.1.0 — 2026-11-06

Keeps the Stream Motion runner from holding its CPU or waiting on a lock a
lower-priority thread holds.

### Fixes

- A blocked Stream Motion send no longer spins. The retry used a
  `SpinSleeper` with 1 ms accuracy for a 250 µs gap, so it never slept and
  only called `sched_yield`, which does nothing for the highest-priority
  thread on its CPU: a transmit stall held that CPU for up to 250 ms per
  packet. Between attempts the runner now sleeps in `poll(2)` for 1 ms,
  waking early to pump each status that arrives. A connection already
  declared errored gets one attempt per packet instead of a retry.
- Commands reach the runner through a lock-free queue (crossbeam-channel)
  instead of a flume channel, whose lock the runner took on every cycle and
  the sending thread held at a lower priority. Received packets still reach
  the driver through a flume channel, whose lock the runner takes for each.
- The runner's queue of received packets is bounded at 1024 and drops the
  oldest when full, so a consumer that stops reading no longer grows it
  inside the runner. `StmoStats::dropped_to_driver` counts the drops.
- The status packet rate is logged when it changes rather than on every
  status.

### Changed

- `spin_sleep` is no longer a dependency.

## 2.0.2 — 2026-10-14

### Changed

- The Stream Motion runner and the HSPO broker carry `LinuxBusyPoll`,
  `LinuxPreferBusyPoll` and `LinuxBusyPollBudget` over to the epoll they wait
  in (`EPIOCSPARAMS`, Linux 6.9+, via fast-talker 0.3.2), so the thread spins
  for the next datagram instead of sleeping until the NIC's interrupt. The
  socket options alone only governed a blocking receive, which these runners
  never do. A kernel without the ioctl logs a warning and keeps the socket's
  own busy polling; a budget above 64 without `CAP_NET_ADMIN` (`EPERM`)
  fails the connect like any other refused socket option. The accepted-option tables are unchanged.
- Needs fast-talker 0.3.2.

### Tests

- The snare suites move to snare 3.1, which builds only under `--cfg snare`:
  they run with `cargo snare test`, and snare is a dev-dependency only under
  `cfg(snare)`, so plain `cargo test` no longer builds it.

## 2.0.1 — 2026-10-06

Fixes for receive loops and idle runners that misbehaved on Windows, and the
snare suites now run there too.

### Fixes

- The Stream Motion driver and the HSPO broker keep receiving after an ICMP
  port unreachable. A receive that reported it (`ECONNREFUSED`, or
  `WSAECONNRESET` on Windows) stopped draining the socket; on Windows mio
  re-arms readiness only after a receive would block, so the socket was never
  reported readable again and the stream went silent. Both loops now log it at
  debug and keep draining, as they do an empty datagram, which the Stream
  Motion driver also used to stop on.
- The RMI and HMI runners no longer spin while idle on Windows. They kept the
  socket registered for writability, which IOCP reports again after every
  read, so an idle connection woke its runner continuously. Writability is now
  requested only while the connection is being established or a write is
  waiting for room.

### Tests

- The snare suites move to snare 3, which builds only under `--cfg snare`:
  they run with `cargo snare test`, and snare is a dev-dependency only under
  `cfg(snare)`, so plain `cargo test` no longer builds it.
- The snare suites run on Windows as well as Linux and macOS. The tests that
  rely on a refused connect failing at once stay on unix (Windows retries
  the SYN and reports the refusal about 2 s later), and those that need a
  thread option an unprivileged process cannot apply stay on Linux.

## 2.0.0 — 2026-10-05

Real-time tuning moves to fast-talker 0.3 option lists, and fixes found by
new decoder fuzzing, simulated-controller and pytest suites. Requires
`fast-talker` 0.3; `snare` is no longer a runtime dependency.

### Breaking changes

- `ThreadConfig` is removed (Rust and Python). Every `connect` and
  `hspo::initialize_broker` takes `thread: &[ThreadOption]` and
  `socket: &[SocketOption]` (re-exported from fast-talker) instead of
  `Option<ThreadConfig>`; in Python `thread=` / `socket=` keywords taking any
  shape fast-talker accepts (`[("rt_priority", 80)]`, `{"dscp": 46}`, ...).
  An empty list applies nothing; `ThreadConfig`'s priority below 1 used to
  set `SCHED_OTHER` with nice -8.
- Each driver accepts only the options that suit its role (stmo: all; hspo:
  all thread options but `MacOsTimeConstraint`, receive-side socket options;
  rmi/hmi: no real-time thread classes, socket `BindDevice`/`Dscp`/
  `LinuxPriority`). A refused option fails `connect` with the new
  `InvalidOption` variant on `StreamMotionError`, `RmiError` and `HmiError`
  (`ValueError` in Python): `rmi does not accept option rt_priority (RtPriority(80))`.
  An option that is attempted and fails now fails `connect` instead of being
  logged.
- `hspo::initialize_broker` returns `HspoBrokerError` (`InvalidOption`,
  `Io`) instead of `HspoBrokerNotInitializedError`.
- `StmoStats` gains `mid_stream_fillers` and `idle_holds`, and is cumulative
  across reconnects of the same driver; `stats()` no longer resets to zero
  while disconnected.
- Python exception types: RMI `Timeout` raises `TimeoutError`; I/O errors
  from RMI and HMI raise the matching `OSError` subclass; HMI `NotConnected`
  raises `ConnectionError` and index errors `IndexError`.
- The `async` feature is an empty alias: `HspoChannel::recv_async` and
  `RmiQueueGeneric::wait_all_async` are always available.

### Added

- `tuning_report()` on `StreamMotionDriver`, `RmiDriver` and `HmiDriver`,
  and `hspo::broker_tuning_report()`: what the connection's options did, as
  `TuningReport` (`ReportSummary` lists) or a `{"thread", "socket"}` dict in
  Python. Options the platform skipped or adjusted are logged.
- Python `fanuc_ucl.apply_process_options(options, *, strict=False)` and
  `ProcessGuard` for process-wide settings.
- STMO: `next_status()`, `recv_status_timeout()`, `set_hold_read_io()`,
  `command_motion_with(motions, more_follows)`, `stats_handle()` /
  `StmoStatsHandle`.
- Python: `packet_name` on RMI `SendPacket`/`ResponsePacket`,
  `AlarmSeverity.None_`, `rmi.PalletizingMode` registered; stubs cover
  `TimeData`, `ApplicationType`, `StmoHandle`, `StmoStats`,
  `has_broker_errored`.

### Fixed

- RMI: replies are framed on `
` across reads and matched out of order
  (instructions by SequenceID, commands by name and echoed fields) instead
  of strictly FIFO; `FRC_Terminate` resolves every pending request;
  `FRC_Disconnect` is sent even when every slot is held and its reply is
  awaited for up to 500 ms; queued and pending requests fail with
  `Disconnected` when the runner exits; the SequenceID wraps to 1 instead of
  overflowing; the connect handshake honours the configured timeout end to
  end, including the TCP connect.
- HMI: requests never reuse a sequence number still awaiting a reply; pending
  and queued requests fail with `NotConnected` whenever the runner exits;
  `connect` reconnects after a dropped connection and tears down a failed
  handshake; reads near the top of the address space and short or malformed
  replies return errors instead of overflowing or panicking; joint-position
  ASG size corrected to 38 bytes.
- STMO: duplicate or overtaken statuses are not answered (counted as
  `stale_statuses`); a sequence restart needs a run of forward-stepping
  statuses; datagrams whose length does not match their type are dropped;
  queued caller messages are applied before a status is answered;
  `fetch_movement_limits` returns as soon as every axis is filled.
- HSPO: one corrupted clock no longer shifts the stream: wraps are settled
  against the packets before them and a contradicted wrap is undone; a
  user-space receive stamp no longer moves the clock offset once a
  kernel-stamped packet has arrived; `destroy_broker` wakes the broker.
- Handles wake every task awaiting any clone, not only the last to poll; a
  lost-wakeup window in STMO and HMI blocking waits is closed.
- Socket, poller and thread-option failures surface from `connect` /
  `initialize_broker` instead of only in the I/O thread's log.
- Python: blocking calls release the GIL; `__version__` reads the
  `fanuc_ucl` distribution; `fanuc_ucl.hmi` etc. resolve as attributes.

### Changed

- Sockets are created with fast-talker's `bind_udp` / `connect_tcp`, so
  options apply before bind/connect. hspo receives through `Timestamped`
  with kernel stamps only and logs datagrams the socket dropped; stmo reads
  transmit errors with `sockets::socket_errors`.
- STMO answer changes (motion batches, `stop`, `set_hold_read_io`, entering
  or leaving a control loop) apply only to statuses received after the call:
  a change made while reacting to status `k` takes effect at `k + 1`.
- `snare` and `atomic-waker` are no longer dependencies; `libc` is only
  pulled in by `stmo`; `hmi` enables `event-listener`.
