# Capstan Drive Closed-Loop Position Control (P / PI / PID)

Closed-loop angle control of a 3D-printed **capstan drive** using a **PIC16F877A** microcontroller, a 37D 131:1 DC gearmotor and a potentiometer for position feedback. The project covers the full loop: mechanical design, manual system identification, controller design in simulation, and real-time tuning on hardware.

> MEE427 PID Control course project · 2026–2027 Fall

<p align="center">
  <img src="images/capstan_drive.jpg" alt="3D-printed capstan drive with the gearmotor and potentiometer" width="520">
</p>

![3D model of the capstan drive following a measured PID step](images/capstan_3d_animation.gif)

*The CAD assembly rendered in 3D. The drum follows the angle logged on the real hardware (PID, 0° → 25°). The cable is added from the measured groove and rim geometry: four wraps sit in the shaft grooves (5.63 mm pitch), and the shaft turns about 10× faster than the drum, in the opposite direction.*

## Highlights

- **Custom 3D-printed capstan drive** designed in Autodesk Inventor (STL files included)
- **Discrete PID in firmware** running at a fixed 50 ms period (Timer1 interrupt), with
  - derivative on measurement plus a low-pass filter (no derivative kick on setpoint steps)
  - integrator clamping (anti-windup) and ±450 PWM output saturation
  - ±0.5° software deadband to stop chattering from ADC noise
  - mechanical end-stop protection in both directions
- **Live tuning over UART**: change mode and gains while the system runs, with every sample logged as CSV
- **Model vs. hardware comparison** in MATLAB: an updated model with a friction deadzone cut the simulation error (RMSE) from **1.6–3.8°** to **0.27–0.33°**

## Hardware

| Test setup | Controller board |
|---|---|
| <img src="images/test_setup.jpg" alt="Test setup with the motor driver and Arduino UART bridge" width="420"> | <img src="images/controller_board.jpg" alt="PIC16F877A controller board and motor driver" width="340"> |


| Part | Role |
|---|---|
| PIC16F877A @ 20 MHz | Controller (ADC, PWM, UART) |
| 37D 131:1 DC gearmotor with encoder | Actuator |
| Robosema HP V3 motor driver | PWM / direction driver |
| B10K potentiometer | Output angle sensor (AN0) |
| Arduino Uno | UART bridge to the PC (9600 → 115200 baud) |
| 3D-printed capstan stage | Mechanical transmission |

### Wiring

![Wiring diagram](images/wiring_diagram.png)

| From | To | Signal |
|---|---|---|
| PIC RC2 / CCP1 (pin 17) | Driver PWM | Motor speed, 10-bit PWM at 1.22 kHz |
| PIC RD0 (pin 19) | Driver DIR | Motor direction |
| Potentiometer wiper | PIC RA0 / AN0 (pin 2) | Output angle, 0–5 V (outer pins to +5 V and GND) |
| PIC RC6 / TX (pin 25) | Arduino D8 | PIC → PC, 9600 baud |
| Arduino D9 | PIC RC7 / RX (pin 26) | PC → PIC, 9600 baud |
| 12 V supply | Driver VIN | Motor power only, kept separate from the 5 V logic supply |

## Results

![Animation of the measured step responses](images/step_response_animation.gif)

*Animation drawn from the real hardware logs (no simulation). An MP4 version is in [`images/step_response_animation.mp4`](images/step_response_animation.mp4).*

Step response from 0° to 25°, measured on the hardware:

| Controller | Gains (Kp / Ki / Kd) | Rise time | Settling time | Overshoot | Steady-state error |
|---|---|---|---|---|---|
| P | 12 / 0 / 0 | 2.35 s | 4.35 s | 0.0 % | 3.87° |
| PI | 12 / 4 / 0 | 1.80 s | 2.50 s | 0.4 % | 0.16° |
| PID | 16 / 4 / 0.8 | 1.60 s | 2.20 s | 0.4 % | 0.35° |

- **P control** stops about 3.9° short: near the target the command becomes too small to overcome static friction (deadzone ≈ ±39 PWM).
- **Adding integral action** removes this error.
- **After real-time tuning**, the final gains **Kp = 34, Ki = 8, Kd = 1.2** move the arm from 5° to 25° in **1.20 s** with 0.4 % overshoot.

![Measured angle and PWM](images/step_response_comparison.png)

| Final PID, both directions | Final PID, two-stage test |
|---|---|
| ![Bidirectional](images/bidirectional_PID_final.png) | ![Final PID](images/two_stage_PID_final_a.png) |

The full analysis, including model identification, the tuning steps and the effect of the stored integral, is in the [project report](docs/MEE427_PID_Report.pdf).

## System identification

The motor was identified manually from open-loop step tests: alternating ±PWM steps with the encoder logged every 10 ms (`data/open_loop/`). [`analysis/identify_motor.py`](analysis/identify_motor.py) computes the speed from the encoder and fits a first-order model `ω(s)/V(s) = K / (τs + 1)`.

![Open-loop identification](images/motor_identification.png)

| Method | τ (s) |
|---|---|
| 63.2 % method, median of 47 steps | 0.061 |
| Least-squares fit to the average step | 0.063 |
| Value used in the design model | 0.0596 |

Adding the integrator from speed to angle gives the position model below.

## Controller

With θ = (ADC − 557) · 36.6 / 125 (average of 8 samples) and eₖ = r − θₖ:

```
Dₖ = 0.7·Dₖ₋₁ + 0.3·[−(θₖ − θₖ₋₁) / Ts]
Iₖ = sat±450( Iₖ₋₁ + Ki·eₖ·Ts )
uₖ = sat±450( Kp·eₖ + Iₖ + Kd·Dₖ )        Ts = 50 ms
```

If |eₖ| < 0.5°, then uₖ = 0 and the integrator is held.

Plant model used for design: `G(s) = K / [s(τs + 1)]`

| Model | K | τ (s) | Extra effects |
|---|---|---|---|
| Ideal (identified from step tests) | 4.131 | 0.0596 | PWM limit |
| Updated | 5.216 | 0.0912 | PWM limit, ±39 PWM friction deadzone, ±0.5° deadband |

## Serial commands

Send over the serial monitor (115200 baud through the Arduino bridge), one per line:

| Command | Action |
|---|---|
| `MODE=P` / `MODE=PI` / `MODE=PID` | Select controller |
| `REF=25` | Setpoint in degrees (0–36.6) |
| `KP=16`, `KI=4`, `KD=0.8` | Set gains |
| `START` / `STOP` | Start or stop the closed loop |
| `STATUS` | Print current state |
| `F` / `B`, `JOG=200` | Manual jog (only when stopped) |

Status messages from the firmware are in Turkish (for example `STOP -> Durduruldu.` means "stopped"). While running, the PIC prints one CSV row every 50 ms:

```
time_ms,reference,adc,angle,error,pwm,mode
```

## Repository structure

```
├── firmware/
│   ├── pic16f877a/      main.c (CCS C, PCM 5.015) + prebuilt main.hex
│   └── uart_bridge/     Arduino Uno serial bridge (AltSoftSerial)
├── analysis/
│   ├── identify_motor.py        Motor identification from the open-loop logs (Python)
│   ├── make_step_animation.py   Builds the step-response animation from the logs
│   ├── make_3d_animation.py     Renders the CAD assembly moving with a measured log
│   └── render_capstan.c         Small software renderer used by make_3d_animation.py
├── matlab/
│   ├── live_log_plot.m     Paste a serial log from the clipboard → plot + simulate
│   └── plot_step_tests.m   Plot the P / PI / PID logs against both models
├── data/
│   ├── closed_loop/     P, PI and PID step-test logs (0° → 25°)
│   └── open_loop/       Open-loop tests used for system identification
├── cad/
│   ├── inventor/        Autodesk Inventor parts (.ipt) and assembly (.iam)
│   └── stl/             Print-ready STL files
├── docs/                Project report (PDF)
└── images/              Photos, wiring diagram and plots
```

## How to run

1. **Firmware:** open `firmware/pic16f877a/main.c` in CCS C (PCM) and build, or flash `main.hex` directly with a PICkit.
2. **Bridge:** upload `firmware/uart_bridge/uart_bridge.ino` to an Arduino Uno. The [AltSoftSerial](https://github.com/PaulStoffregen/AltSoftSerial) library is required. Connect PIC TX (RC6) to D8 and PIC RX (RC7) to D9.
3. **Test:** open the serial monitor at 115200 baud, then send `MODE=PID`, `REF=25`, `START`.
4. **Plots:** run `matlab/plot_step_tests.m` to reproduce the comparison figures from `data/closed_loop/`, and `python analysis/identify_motor.py` for the identification plot.

## Future work

- **Reset the integrator when the setpoint changes.** The same 5° → 25° move took 1.20 s in one test and 2.35 s in another, because the integral stored during the previous move was different (+37 vs −88 PWM).
- **Feedforward friction compensation.** Adding about ±39 PWM in the direction of motion would cancel most of the static friction deadzone, so P-only control would no longer stop short of the target.
- **Use the encoder in the loop.** The motor encoder has much finer resolution than the potentiometer (one ADC count is 0.29°), which would reduce the short correction pulses near the target.
- **Validate the model on separate data,** with several step sizes and in both directions.

## CAD parts

All parts were designed in Autodesk Inventor and 3D-printed. Each part has a native `.ipt` file in `cad/inventor/` and a print-ready `.stl` file in `cad/stl/`.

| Part | Description |
|---|---|
| `capstan_drum` | Output drum (sector) driven by the cable; carries the potentiometer |
| `drive_shaft` | Grooved capstan shaft on the motor side |
| `base_housing` | Base housing |
| `support_frame` | Main support frame |
| `frame_plate` | Flat frame plate |
| `pivot_arm` | Arm with the bearing boss |
| `brace_arm` | Stiffening brace arm |
| `knurled_nut` | Knurled nut |
| `capstan_assembly` | Full assembly (`.iam` / single `.stl` for viewing) |

`cad/inventor/early_concept/` holds an earlier design concept.

**Opening the assembly:** the part files were renamed for this repository, and the motor and potentiometer models are not included because they belong to their makers. Inventor will ask to resolve the missing links when `capstan_assembly.iam` is opened. Point it to the renamed parts, and download the 37D gearmotor STEP model from [Pololu](https://www.pololu.com) and a potentiometer model. The STL files can be printed without any of this.

---

## Türkçe özet

Bu projede 3D yazıcıyla basılmış bir **capstan mekanizmasının** açısını **PIC16F877A** ile kapalı çevrimde kontrol ettim. Mekanik tasarım Autodesk Inventor'da yapıldı. Motor modeli adım cevabı deneyleriyle elle çıkarıldı. P, PI ve PID kontrolcüler önce MATLAB'da simüle edildi, sonra donanım üzerinde UART üzerinden canlı olarak ayarlandı.

Son PID kazançlarıyla (Kp = 34, Ki = 8, Kd = 1.2) kol 5°'den 25°'ye **1.20 saniyede** ulaşıyor ve aşım %0.4'te kalıyor. Sürtünme ölü bölgesini içeren güncellenmiş model, gerçek ölçümlerle 0.3° civarında hata ile örtüşüyor.
