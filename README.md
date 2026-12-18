# flightsim

A 6-DOF fixed-wing flight simulator. The physics core is a dependency-free C++20 library; a real-time server streams the aircraft state over UDP, and a Unity client that renders it is on the way.

![Elevator doublet response](media/doublet.png)

*The Aerosonde UAV trimmed at 25 m/s and 100 m, hit with a 2° elevator doublet at t = 5 s. The plot shows three natural modes at once: the short-period mode in angle of attack (damped within about 2 s), the phugoid in altitude and airspeed (period about 13 s), and the slowly diverging spiral mode in roll.*

## What it does

- Rigid-body Newton-Euler equations with a unit-quaternion attitude, integrated with fixed-step RK4 (5 ms)
- International Standard Atmosphere up to 20 km
- Stability-derivative aerodynamics with a smooth stall model, plus a motor and propeller model
- A Newton-Raphson trim solver for straight and level flight (6 unknowns, 6 residuals)
- A command-line scenario runner that writes CSV, and a plotting script
- A real-time server: 200 Hz fixed-step physics, 60 Hz state packets over UDP, pilot input from the network

The core has no I/O and no global state, so every piece is unit tested in isolation and runs deterministically.

## Build and test

Requires CMake 3.25+ and a C++20 compiler. CI builds and tests on Ubuntu (GCC) and macOS (Apple Clang) with warnings as errors.

```sh
cmake --preset debug          # AddressSanitizer + UndefinedBehaviorSanitizer
cmake --build --preset debug
ctest --preset debug

cmake --preset release
cmake --build --preset release
```

## Run a scenario

```sh
./build/release/apps/fsim_cli/fsim_cli --output output/doublet.csv
```

```text
trim      alpha 3.09 deg, elevator -7.76 deg, throttle 0.774, 5 iterations, residual 1.6e-15
simulated 60.0 s in 12000 steps, wall 19.0 ms, 3159x real time
final     altitude 98.95 m, airspeed 25.16 m/s
wrote     output/doublet.csv
```

`fsim_cli --help` lists the options (airspeed, altitude, duration, step size, doublet timing and amplitude). To plot a run:

```sh
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt
.venv/bin/python tools/plot.py output/doublet.csv media/doublet.png
```

## Run the real-time server

```sh
./build/release/apps/fsim_server/fsim_server
```

The server trims the aircraft, then runs it in real time. It sends a state packet to `127.0.0.1:47800` 60 times a second and accepts pilot input packets on UDP port 47801. Without input it flies the trim controls. A standard-library Python client receives the stream, checks sequence numbers and can send input:

```sh
python3 tools/udp_client.py --seconds 10 --throttle 0.9
```

### Protocol

Every field is written one at a time in little-endian order (no struct copies, so padding and byte order cannot leak into the wire format).

| Bytes | Field | Type |
|---|---|---|
| 0–1 | magic `0x4653` ("FS") | u16 |
| 2 | version (1) | u8 |
| 3 | type: 1 state, 2 input | u8 |
| 4–7 | sequence number | u32 |
| 8–15 | simulation time (s) | f64 |

The state packet (96 bytes) follows the header with 20 `f32`: NED position, attitude quaternion (w, x, y, z), body velocity, body rates, airspeed, α, β and the applied elevator, aileron, rudder and throttle. The input packet (32 bytes) carries elevator, aileron and rudder stick positions in [−1, 1] and throttle in [0, 1]; centred sticks fly the trim deflections.

## Results

| Check | Result |
|---|---|
| RK4 order of convergence (error ratio when dt is halved) | 3.999, 4.000, 4.000 |
| Torque-free tumble about the intermediate axis, 30 s: energy drift | 6.6e-12 (relative) |
| Same run: angular momentum drift | 2.7e-10 (relative) |
| Free fall against the analytic solution, 3 s | < 1e-9 m |
| Trim at 25 m/s, 100 m | α 3.09°, δe −7.76°, throttle 0.774, 5 iterations, residual 1.6e-15 |
| Trimmed aircraft released for 60 s | altitude and airspeed held within 1e-3 |
| Rigid-body step (release, Apple M3) | ~110 ns, ~45 000× real time |
| Full aircraft step, aerodynamics included | ~500 ns, ~10 000× real time |
| 10-minute real-time run (release, Apple M3, localhost) | 600.00 s simulated in 600.01 s wall; 36 001 packets, 0 lost, 0 reordered |
| Same run: physics step p50 / p99 | 3.1 µs / 11.1 µs (budget 5 ms) |
| Same run: wake-up lateness p50 / p99 | 1.0 ms / 2.1 ms (macOS timer coalescing, absorbed by the accumulator) |

Step timings come from `build/release/bench/fsim_bench`.

## Model

| Part | Choice |
|---|---|
| Frames | Flat-earth NED for position, FRD body axes for velocity, rates, forces and moments |
| Attitude | Unit quaternion (Hamilton convention, body to NED), renormalized after every step |
| Integrator | Classic RK4, fixed 5 ms step |
| Atmosphere | ISA troposphere (lapse rate 6.5 K/km) and isothermal lower stratosphere to 20 km |
| Aerodynamics | Linear stability derivatives; lift blended into flat-plate lift past stall with a sigmoid; induced drag from the aspect ratio and Oswald efficiency |
| Propulsion | DC motor and propeller in torque balance; thrust along +x, reaction torque about −x |
| Trim | Unknowns α, β, δe, δa, δr, δt; residuals are the six body-axis accelerations; central-difference Jacobian; Gaussian elimination with partial pivoting |

Aircraft parameters are the Aerosonde UAV data from Beard and McLain, taken from their companion code without modification.

## Limitations

- **The spiral mode is unstable.** With the Aerosonde coefficients, Cℓβ·Cnr < Cnβ·Cℓr, so a lateral disturbance slowly grows into a spiral dive (roll doubles about every 10 s). This is a property of the data, not a bug, and a test checks it. Without an autopilot, long runs drift into a bank.
- **The propeller fit is only valid near cruise throttle.** The thrust and torque coefficients are quadratic fits; below about 50 % throttle at cruise speed thrust stops increasing with throttle.
- Flat, non-rotating earth; no wind or turbulence.
- No actuator dynamics or deflection limits; the trim solver does not clamp throttle to [0, 1].
- Rigid airframe; no ground contact model.

## Layout

```text
core/      physics library (math, rigid body, RK4, atmosphere, aerodynamics, trim) and its tests
net/       UDP packet serialization
apps/      fsim_cli scenario runner, fsim_server real-time loop
bench/     step timing
tools/     plotting script, UDP test client
media/     README figures
```

## Roadmap

- Unity client: snapshot interpolation, chase camera, HUD, keyboard and gamepad input
- End-to-end latency and packet-loss measurements

## References

- R. W. Beard and T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012. Aerosonde parameters from the companion repository [randybeard/mavsim_public](https://github.com/randybeard/mavsim_public) (`parameters/aerosonde_parameters.py`).
- *U.S. Standard Atmosphere, 1976*, NOAA/NASA/USAF.
- B. Etkin and L. D. Reid, *Dynamics of Flight: Stability and Control*, 3rd ed., Wiley, 1996.

## License

MIT
