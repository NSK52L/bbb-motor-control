# Real-time DC motor speed control on the BeagleBone Black

A potentiometer sets a speed reference. A multithreaded C program on the BeagleBone Black (BBB) drives a DC motor with PWM, measures its speed with a custom Linux kernel driver, and corrects it with a PID controller every 100 ms.

**Authors:** Nour KHEMIRI and Nerimen SAHLI, National Engineering School of Tunis (ENIT), Real-Time Embedded Systems course project.

![Test bench](website/media/photos/test-bench.jpg)

## How it works

```
Potentiometer ─► ADC ─► reference ─► PID ─► PWM ─► motor driver ─► motor
                                      ▲                              │
              calibration table ◄─ /proc/SpeedM_dev ◄─ driver ◄─ encoder
```

The driver timestamps each rising encoder edge and reports the period in nanoseconds. A 50-point calibration table converts this period into the PWM value that normally produces that speed, so reference and measurement share one unit.

A timer wakes four `SCHED_FIFO` threads: a dispatcher (with a heartbeat output), ADC acquisition, speed acquisition, and control/logging.

| Folder | Content |
|---|---|
| `app/` | Control program and PID library |
| `driver/` | Speed-measurement kernel module and Device Tree overlay |
| `results/` | CSV logs and plots of each test |
| `tools/` | Plot generator |
| `website/` | Project website, photos and videos |

## Hardware

| Signal | BBB pin |
|---|---|
| Potentiometer (AIN3) | P9_38 |
| PWM to motor driver (EHRPWM1A) | P9_14 |
| Second driver input, held at 0 (EHRPWM1B) | P9_16 |
| Encoder input (GPIO0_30) | P9_11 |
| Driver activity output | P8_10 |
| Program heartbeat | P8_07 |

> ⚠️ BBB GPIOs accept **3.3 V** at most and the analog inputs **1.8 V** at most. Power the potentiometer from VDD_ADC (P9_32) and GNDA (P9_34). The encoder needs a suitable interface circuit and a common ground.

The build files were reorganized after the last hardware test and have not been run on a board since. The project was built on a school test bench. Its motor, driver board and encoder references are not documented, so another setup needs its own calibration table (in `app/control_c_lib.c`) and gains.

## 1. Prepare the SD card

Tested system: Debian 12 (bookworm), kernel `6.12.100-bone-rt-r67` (PREEMPT_RT). Download an AM335x Debian 12 image from [BeagleBoard.org](https://www.beagleboard.org/distros).

Write it with [balenaEtcher](https://etcher.balena.io/), or on Linux:

```bash
lsblk    # identify the SD card
xzcat image.img.xz | sudo dd of=/dev/sdX bs=4M status=progress conv=fsync
```

> ⚠️ Replace `/dev/sdX` with your SD card. `dd` erases the target disk without asking.

Before removing the card, open `sysconf.txt` on its boot partition, uncomment these lines, set your own passwords and save:

```
root_password=<password>
user_name=beagle
user_password=<password>
```

## 2. First boot

1. Insert the card, hold the **BOOT** button (S2), power the board, then release.
2. Connect the board to the PC by USB. `ip a` on the PC should show a new `enx…` interface.
3. Connect with `ssh beagle@192.168.7.2`. If it fails, power off and boot again.

Connect an Ethernet cable if you need to install packages on the board.

## 3. Install the speed driver

The program is cross-compiled on the PC (section 4), but the overlay and the kernel module are built on the board.

**Copy the sources** (from the PC, in the project folder):

```bash
scp -r driver beagle@192.168.7.2:/home/beagle/
```

**Build and install the overlay** (on the board, as are all the following commands):

```bash
sudo apt install build-essential device-tree-compiler gpiod linux-headers-$(uname -r)
cd ~/driver
dtc -@ -I dts -O dtb -o SpeedMmeas.dtbo SpeedMmeas.dts
sudo cp SpeedMmeas.dtbo /boot/dtbs/$(uname -r)/overlays/
```

Add `uboot_overlay_addr6=SpeedMmeas.dtbo` to `/boot/uEnv.txt`, then reboot.

**Check that the device is recognized:**

```bash
ls /proc/device-tree/    # SpeedM_device must appear
```

**Build and load the module:**

```bash
cd ~/driver
make
gpioinfo                                # GPIO state before loading
sudo insmod speed_measure.ko
gpioinfo | grep -i inputcapture         # the lines are now taken by the driver
lsmod | grep speed_measure
sudo dmesg | grep SpeedM
sudo cat /proc/SpeedM_dev               # turn the motor by hand: the value changes
```

The module must be loaded again after each reboot.

## 4. Build the program (on a Linux PC)

You need an ARM hard-float cross-compiler, a copy of the board's `/usr/include` and `/usr/lib` (the sysroot), and **libgpiod 2.x** built for ARM. Debian 12 ships libgpiod 1.6, which this code does not support.

```bash
cd app
make SYSROOT=/path/to/sysroot GPIOD_DIR=/path/to/libgpiod-arm
scp build/pid_controller /path/to/libgpiod-arm/lib/libgpiod.so* beagle@192.168.7.2:/home/beagle/
```

## 5. Run

> ⚠️ Start with the potentiometer at minimum and stay near the motor supply switch. Do not rely on the software safety stop: after a stall, the driver keeps reporting the last measured period.

Test in this order:

| Test | Command | What to check |
|---|---|---|
| Loopback (P9_14 wired to P9_11, no motor) | `-m test -l loopback.csv` | Period reads about 10 ms |
| Simulated motor | `-m sim -l simulation.csv` | Simulated speed follows the potentiometer |
| Open loop | `-m test -l open_loop.csv` | Motor follows the potentiometer |
| P only | `-m pid -i 0 -d 0 -l p_only.csv` | Closed loop without I and D |
| PID | `-m pid -l pid.csv` | Closer tracking |

Prefix each command with `sudo ./pid_controller`. Remove the loopback wire before connecting the encoder. Stop with `s` + Enter or Ctrl+C. Logs are appended, so use a new file name for each run.

Options: `-p`, `-i`, `-d` set the gains, `-D` the duration in seconds, `-a` the speed averaging length, `-n` disables PWM output.

## Results

All PID runs used KI = 19000 and KD = 2190. Only KP changed.

| Run | KP | Median error (% of PWM period) | Median command change per step |
|---|---|---|---|
| P only | 61000 | 0.96 | 20 µs |
| Initial PID, run 1 | 61000 | 2.31 | 183 µs |
| Initial PID, run 2 | 61000 | 0.71 | 113 µs |
| Improved PID, run 1 | 6100 | 0.19 | 13 µs |
| Improved PID, run 2 | 6100 | 0.18 | 13 µs |

Lowering KP removed most of the oscillation. The potentiometer was turned by hand, so runs are not identical and the figures are indicative. The error is computed from the calibrated encoder period, not from an independent speed sensor.

**Before (KP = 61000)**

![PID with KP = 61000](results/5-pid-initial/run1.png)

**After (KP = 6100)**

![PID with KP = 6100](results/6-pid-improved/run1.png)

The simulation and P-only logs were also recorded with KP = 61000. To reproduce them, add `-p 61000`.

**Timing:** median processing time was about 0.6 ms (maximum below 1 ms) for a 100 ms period. 99 % of ticks had less than 1 ms of jitter, with one delay of about 22 ms at startup. These measurements do not prove a hard real-time guarantee.

To regenerate the plots: `pip install pandas matplotlib`, then `python tools/plot_log.py`.

## Limitations

- No timeout on the encoder: a stopped motor can keep its last speed value.
- Only the period is measured, not the pulse high time (`ht_ns` is `-1` in the logs).
- One motor direction only.
