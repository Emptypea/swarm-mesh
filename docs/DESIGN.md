# Design

## The constraints

| Constraint | Consequence |
|---|---|
| ESP-NOW frames carry 250 bytes | 17 bytes of header and tag leave 233; a 6 KB image is 27 fragments + 4 parity |
| 20 peers maximum | 16 nodes; MACs are derived from node ids, so there is no pairing |
| One radio, one channel | Every relay repeats each byte on the same air: two hops halve the throughput |
| Unicast has a hardware ack and retries, broadcast has neither | Data is unicast hop by hop; the ack doubles as a fast failure detector |

## Routing

Every node broadcasts a hello every 200 ms with its full routing table and how well it hears
each neighbour. A route is a destination, a sequence number that only the destination
increments, a cost and a hop count.

**No loops.** A node remembers the best (seq, cost) it ever advertised per destination, and
only uses a neighbour whose advert is strictly better (RFC 8966, section 2.4). Next hops then
always descend, so a cycle cannot form, even with lost or stale hellos. If the only path left
fails that test, the node floods a request and the destination issues a new sequence number.

**Link cost** is the expected number of transmissions (from both directions' hello delivery),
plus a penalty within 10 dB of the sensitivity floor, so a drone flying away changes relay
*before* the link breaks. A new path must be about 12% cheaper, to stop flapping.

**Failover.** Three unicasts in a row without a hardware ack kill a link immediately. The
next hop is looked up per attempt, so packets already queued go out via the new path. With no
traffic to reveal the failure, 1.2 s without a hello does it.

**Reboots** break the proof, because a node forgets what it advertised. So a booting node
announces itself (neighbours drop their routes through it at once) and does not route for
1.4 s, longer than anyone remembers it. Its sequence number restarts at 0, not at a random
value: wraparound comparison is not transitive over large jumps.

## Traffic classes

Strict priority: routing, commands, telemetry, video. Each has its own queue and maximum age,
so late data is dropped, not delivered late.

**Commands** are acknowledged end to end and retried until a deadline. Each drone has a random
per-boot session and only accepts increasing counters, which gives both at-most-once execution
and replay protection. A repeated counter is acknowledged but not run again.

**Video** is never retransmitted end to end; a late frame is worthless. One XOR parity per 8
fragments repairs one loss per group, and groups are interleaved so bursts spread out. A node
accepts a new frame only when the last one has left, so a slow path lowers the frame rate
instead of building delay. The sender also paces itself by hop count, leaving air for relays.

## Trade-offs, simulated

A 6 KB image offered 30 times a second from the far end of a chain, plus commands to the same
drone. Node spacing gives each rate the same 15 dB margin. Reproduce with `build/bench`.

| PHY | hop length m | hops | video fps (6 KB) | video latency p50 / p95 ms | command RTT p50 / p95 ms | commands acked |
|---|---|---|---|---|---|---|
| 1M DSSS | 383 | 1 | 10.0 | 77 / 80 | 9 / 20 | 200/200 |
| 1M DSSS | 383 | 2 | 3.5 | 223 / 305 | 56 / 417 | 184/200 |
| 1M DSSS | 383 | 3 | 2.3 | 351 / 468 | 56 / 180 | 199/200 |
| 1M DSSS | 383 | 4 | 2.1 | 402 / 530 | 68 / 166 | 199/200 |
| 6M OFDM | 215 | 1 | 30.0 | 15 / 16 | 2 / 4 | 200/200 |
| 6M OFDM | 215 | 2 | 15.0 | 52 / 54 | 9 / 23 | 200/200 |
| 6M OFDM | 215 | 3 | 13.2 | 54 / 73 | 8 / 24 | 200/200 |
| 6M OFDM | 215 | 4 | 12.5 | 56 / 76 | 9 / 26 | 200/200 |
| 24M OFDM | 100 | 1 | 30.0 | 7 / 8 | 1 / 2 | 200/200 |
| 24M OFDM | 100 | 2 | 30.0 | 27 / 27 | 1 / 2 | 200/200 |
| 24M OFDM | 100 | 3 | 29.0 | 27 / 28 | 3 / 4 | 200/200 |
| 24M OFDM | 100 | 4 | 15.0 | 39 / 44 | 4 / 5 | 200/200 |

- **Range costs throughput.** 1 Mbps reaches 1.8 times as far as 6 Mbps, but the video falls
  to 2-4 fps after one relay, and some commands miss their 1 s deadline.
- **6 Mbps is the default**: 12-15 fps over 2-4 hops. ESP-NOW's own default is 1 Mbps.
- Hellos are sent at the data rate on purpose. Slower ones would advertise links too weak for data.

Failover, on ground / two relays / drone with telemetry every 10 ms and the active relay killed
(40 runs): median 49 ms without data, worst 61 ms.

**Read these as comparisons, not predictions.** The simulator models path loss, fading,
collisions, hidden terminals and MAC retries. It does not model antenna orientation, multipath,
other Wi-Fi, or ESP-NOW driver overhead. Expect real throughput to be lower and real failover
slower.

## Security limits

Frames carry a SipHash-2-4 tag under one shared key.

- **Not encrypted.** Anyone in range can watch the video and read commands.
- **One key for all.** A captured drone exposes it, and with it the ability to send commands.
- **Only commands are replay-proof.** Replayed hellos could disturb routing for a while.
- **No defence against jamming.** Nothing on 2.4 GHz has one; hence the failsafe.

## Not done

- Hardware testing: range, throughput, driver timing and free heap are all unmeasured.
- Multiple channels or a second radio, the only real cure for relays sharing air.
- Swarm coordination or flight control. This is the network only.
- Regulatory limits on transmit power vary by country; the firmware uses the core's default.
