# Redline

An engine-sound simulator written in Rust. It has 36 engines, from a 125 cc two-stroke to a 30-litre radial. You drive them from a dashboard window, or render them to WAV files from the command line. It uses no audio samples and no crates: the simulation, the drawing and the Windows bindings are all in this repository.

![The dashboard: Grand Tourer V12 at full throttle in fifth gear](docs/screenshots/gt-v12.png)

## Screenshots

| | |
|---|---|
| ![Muscle V8 accelerating in second gear](docs/screenshots/muscle-v8.png) | ![Rally Five-cylinder on the rev limiter](docs/screenshots/rally-five.png) |
| Muscle V8, accelerating in second gear | Rally Five-cylinder, on the rev limiter |
| ![Radial Nine with its propeller display](docs/screenshots/radial-nine.png) | ![Spectrogram of the Grand Tourer V12](docs/screenshots/gt-v12-spectrogram.png) |
| Radial Nine, turning a propeller | Spectrogram of the V12 on the dyno, from `redline analyse gt-v12 --script sweep --png OUT.png` |

## Build and run

You need Rust 1.88 or newer and nothing else.

```
cargo run --release                     # open the window
cargo run --release -- drive gt-v12     # open it with a particular engine
cargo run --release -- render gt-v12    # write gt-v12-show.wav
```

The window and live sound need 64-bit Windows 10 or 11. The rest of the command line is meant to work on other systems too, but it has only been run on Windows. Always use `--release`.

## Keys

| Key | Does |
|---|---|
| W or Up | Gas |
| S or Down | Brake |
| V | Clutch |
| X or Right, Z or Left | Shift up, shift down |
| N | Neutral |
| Space | Blip the throttle |
| 1 to 9 | Hold the gas at 10 to 90 % |
| 0 | Let go of it again |
| Page Up, Page Down | Previous, next engine |
| Home, End | First, last engine |
| E | Ignition |
| G | Automatic or manual gearbox |
| T | Traction control |
| B | Tyre and wind noise, off at the start |
| A | Autopilot |
| C | Next microphone: outside, engine bay, cabin, trackside |
| R | Start or stop recording to `recordings/` in the current folder |
| + and - | Volume |
| H or F1 | Help |
| Q or Esc | Quit (Esc closes the help first) |

With the mouse you can drag the pedals and the volume, and click engines and switches. Pressing a pedal takes over from the autopilot. For launch control, hold brake and gas together in first gear, then let go of the brake.

A recording is what you hear, so it follows the volume setting. `render` always writes full level.

## Command line

```
USAGE
  redline                          open the window
  redline drive [ENGINE]           open the window with this engine
  redline list                     every engine
  redline render ENGINE [OUT.wav]  write a WAV file
  redline render-all DIR           one WAV file per engine
  redline analyse ENGINE|FILE.wav  measure the sound (engine: also a table of steady conditions)
  redline test [ENGINE]            self-test of one or every engine; exit code 1 if anything fails
  redline bench [ENGINE]           how many times faster than real time
  redline screenshot ENGINE OUT.png  draw the dashboard without a window

ENGINE is an id, a number from `list`, or the start of a name if only one engine matches.

OPTIONS
  --script NAME   what to play (render, render-all, analyse). Default show
                    show    the autopilot: start, idle, revs, a drive
                    idle    idling
                    sweep   on the dyno: slowly up at full throttle, down with it closed
                    pull    full throttle through the gears
                    rev     blips and the limiter, in neutral
  --seconds N     length. The default depends on the script
  --mic NAME      outside (default), bay, cabin or trackside
  --png OUT.png   analyse: also draw a spectrogram
  --json          analyse: machine-readable
  --rpm N         analyse a file: its constant four-stroke engine speed, for order analysis
  --size WxH      screenshot: default 1280x800
  -h, --help      this text
  -V, --version

EXIT CODES
  0 success, 1 failure, 2 wrong usage
```

## How the sound is made

Each cylinder is a small volume of gas that is compressed, burnt and let out through its valves or ports, 96,000 times a second. The bursts of exhaust travel as pressure waves through a network of pipes, where they reflect at every junction, silencer and open end. What leaves the tailpipe is the exhaust sound. The intake and the vibration of the block are simulated alongside it.

The same gas pressure turns the crank, so load, throttle, rev limiter, clutch, gears and tyres all change the sound. No two cycles burn exactly alike, which keeps it from sounding like a loop.

Some sources are synthesised instead of simulated from gas flow: turbo and supercharger whine, dump valve, starter, gear whine, propeller, tyres and wind. A microphone position, a little room sound and a limiter come last. [DESIGN.md](DESIGN.md) has the signal flow and the rules for each module.

## Engines

**V engines**

| Id | Name | Redline, rpm | |
|---|---|---:|---|
| `muscle-v8` | Muscle V8 | 6,500 | 7.0 L cross-plane V8: uneven firing on each bank makes the burble |
| `blown-v8` | Supercharged V8 | 6,600 | 6.2 L cross-plane V8 under a Roots blower: burble topped by a rising whine |
| `stock-car` | Small-block Stock Car | 9,000 | 5.9 L pushrod V8 at 9000 rpm through open boom tubes: a flat, tearing roar |
| `flat-plane-v8` | Flat-plane V8 | 9,000 | 4.5 L V8 with a 180-degree crank: two even-firing fours make a hard howl |
| `exotic-v10` | Exotic V10 | 8,700 | 5.2 L 90-degree V10: 54/90 firing puts a growl under the five-note wail |
| `gt-v12` | Grand Tourer V12 | 8,900 | 6.5 L 65-degree V12 to 8900 rpm: six pulses a turn blend into one long scream |
| `gp-v10` | Grand Prix V10 | 19,000 | 3.0 L 90-degree V10 at 19000 rpm: open 5-1 pipes, a shriek near 1.6 kHz |
| `gp-v6` | Grand Prix V6 Turbo | 13,000 | 1.6 L single-turbo V6: 90/150 firing through one pipe, hoarse and hollow |
| `twin-turbo-v6` | Twin-turbo V6 | 7,100 | 3.8 L even-firing V6: two small turbos smooth three pulses a turn to a growl |
| `hyper-w16` | Hyper W16 | 6,800 | 8.0 L quad-turbo W16: eight pulses a turn, lopsided per bank, a deep dense hum |

**Inline and boxer**

| Id | Name | Redline, rpm | |
|---|---|---:|---|
| `turbo-six` | Turbo Straight-six | 7,300 | 3.0 L iron six, one big turbo: smooth low-order howl, slow spool, dump valve |
| `motorsport-six` | Motorsport Six | 8,000 | 3.2 L straight-six on six throttles: metallic rasp behind, honking intake ahead |
| `rally-five` | Rally Five-cylinder | 8,200 | 2.1 L turbo five: 144-degree gaps give the off-beat warble between four and six |
| `hot-hatch` | Hot Hatch Four | 8,400 | 2.0 L four, second cam at 5900 rpm: polite until it suddenly yells to 8400 |
| `rally-four` | Rally Four Turbo | 7,500 | 2.0 L turbo four with anti-lag: hard bark on power, gunfire off it |
| `eco-three` | Eco Three | 6,500 | 1.0 L turbo triple: three pulses every two turns, a soft thrum through two boxes |
| `air-cooled-six` | Air-cooled Flat-six | 6,800 | 3.6 L air-cooled boxer six: two even threes, dry clatter and a hollow growl |
| `race-flat-six` | Race Flat-six | 9,000 | 4.0 L boxer six at 9000 rpm: each bank a howling three, open trumpets on top |
| `boxer-turbo` | Boxer Four Turbo | 6,900 | 2.5 L flat-four: unequal headers pair up the pulses into the off-beat rumble |

**Bikes**

| Id | Name | Redline, rpm | |
|---|---|---:|---|
| `cruiser-twin` | Cruiser V-twin | 5,500 | 1.7 L 45-degree twin on one crankpin: bang-bang, pause, the potato beat |
| `l-twin` | Italian L-twin | 10,700 | 1.2 L 90-degree twin, 270/450 firing: big pistons, a booming uneven gallop |
| `superbike-four` | Superbike Four | 14,500 | 1.0 L inline four to 14500 rpm: even 180-degree firing, a scream near 480 Hz |
| `crossplane-four` | Crossplane Four | 14,000 | 1.0 L four firing 270-180-90-180: a snarl like half of a V8 spun to 14000 rpm |
| `adventure-single` | Adventure Single | 7,500 | 0.65 L single: one bang every two turns, so each thump is heard on its own |
| `dirt-bike` | Two-stroke Dirt Bike | 9,500 | 250 cc two-stroke: gurgles off the pipe, then the chamber rings and it shrieks |
| `gp-125` | GP 125 Two-stroke | 13,500 | 125 cc two-stroke racer: a short, fat chamber and 13500 rpm, an angry hornet |
| `two-stroke-triple` | Two-stroke Triple | 8,000 | 750 cc two-stroke triple: three separate chambers, ring-a-ding over fin rattle |

**Oddballs**

| Id | Name | Redline, rpm | |
|---|---|---:|---|
| `twin-rotor` | Twin-rotor Turbo | 8,000 | 1.3 L rotary: no valves, ports that snap open. Brap-brap idle, buzz-saw top |
| `four-rotor` | Four-rotor Le Mans | 9,000 | 2.6 L peripheral-port rotary, no muffler: four slamming ports a turn, a shriek |
| `warbird-v12` | Warbird V12 | 3,000 | 27 L supercharged V12, one stub per cylinder: a crackling roar over the prop |
| `radial-nine` | Radial Nine | 2,600 | 30 L radial: firing 1-3-5-7-9-2-4-6-8 round a ring gives a loose, loping rumble |
| `top-fuel` | Top Fuel V8 | 7,900 | 8.2 L nitro V8: still burning as the valves open, one open pipe each, violent |

**Heavy duty**

| Id | Name | Redline, rpm | |
|---|---|---:|---|
| `semi-truck` | Semi-truck Diesel | 2,100 | 13 L turbodiesel six: hard combustion knock, deep even drone, whistling turbo |
| `two-stroke-diesel` | Two-stroke Diesel V8 | 2,100 | 9.3 L blown two-stroke: eight bangs a turn sound twice the revs, a howling bus |
| `diesel-pickup` | Diesel Pickup | 3,300 | 6.7 L pushrod turbodiesel six: rattle at idle, then a hollow roar and whistle |
| `vintage-tractor` | Vintage Tractor Twin | 1,100 | 5.3 L twin at walking pace: pop-pop and a long pause while the flywheel coasts |

`redline list` prints this table for the version you have.

## Adding an engine

An engine is plain data: an `EngineSpec`, described field by field in `src/spec.rs`.

1. Copy the most similar function in `src/catalog/` (`vee.rs`, `inline.rs`, `small.rs` or `heavy.rs`), and add yours to the `engines()` list at the top of that file.
2. Give it a new `id`. Set the firing angles, displacement, redline, peak torque and cam timing.
3. Lay the exhaust pipe by pipe, with real lengths and diameters. This shapes the sound more than anything else.
4. Run `cargo test --release`, then `redline test your-id`, `redline analyse your-id` and `redline bench your-id`. It has to run at least 3 times faster than real time to pass.
5. Listen to it.

## Limits

- Nobody building this could hear it. It was written by an AI, tuned by measurement (engine orders, noise, spectrum, dynamics) and by the owner's feedback. The measurements catch faults; they do not prove that an engine sounds right.
- The engines are modelled on kinds of real engines, not matched against recordings of particular ones. Many numbers are estimates.
- The gas model is one-dimensional and simplified. Peak torque is scaled to a target figure.
- The simulation runs on one processor core. The largest engines use the most, up to about 20 % of a core on the development PC. The LOAD gauge shows it; near 100 % the sound will drop out.
- From key press to sound takes about 50 ms, plus whatever Windows and the sound device add. The pedal, throttle and manifold then respond at their own speed, as in a car.

## Credits

Two projects inspired this one. Both are under the MIT licence:

- [engine-sim](https://github.com/ange-yaghi/engine-sim) by Ange Yaghi
- [firing-order](https://github.com/Meenic/firing-order) by Meenic

The simulation code here was written for this project, and no samples were taken from either one. Some things do come from firing-order: part of the engine line-up, a dozen engine names, the friction curve, and starting figures for some engines, which were then reworked.

## Licence

[MIT](LICENSE). The notice for the parts taken from firing-order is in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
