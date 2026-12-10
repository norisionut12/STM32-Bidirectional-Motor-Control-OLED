# STM32 Bidirectional Motor Control with OLED

Buta Noris Ionuț

In this project I control the speed and the direction of a DC motor with a potentiometer. The STM32 board reads the potentiometer, sends a PWM signal to an L293D motor driver and shows the speed and the direction on a small OLED screen.

### Project video

[![Project video](https://img.youtube.com/vi/iiBoR9vVaX8/hqdefault.jpg)](https://youtube.com/shorts/iiBoR9vVaX8)

## How it works

**Direction.** The L293D is an H-bridge. It can change the polarity of the voltage on the motor, so the motor can turn in both directions. I control the direction with two pins of the STM32, IN1 and IN2:

- IN1 = 1 and IN2 = 0: the motor turns forward
- IN1 = 0 and IN2 = 1: the motor turns backward
- IN1 = 0 and IN2 = 0: the motor stops

**Speed.** For the speed I use PWM (Pulse Width Modulation). The motor does not get the voltage all the time. The voltage is turned on and off very fast, 1000 times every second. When the ON time is longer, the motor turns faster.

**Display.** The OLED screen is connected with I2C. It shows the speed in percent, a speed bar, the direction and the ADC and PWM values.

## Components

- Nucleo-L476RG board (STM32L476RG microcontroller)
- L293D motor driver
- DC motor
- SSD1306 OLED display, 128 x 64 pixels, I2C
- Potentiometer

## Pins (set in STM32CubeMX)

- PA0 (A0 on the Nucleo): ADC1 input, connected to the middle pin of the potentiometer. The other two pins of the potentiometer go to 3.3V and GND.
- PA8 (D7): PWM signal from TIM1 channel 1, connected to the EN pin of the L293D
- PA9 (D8): connected to IN1 of the L293D
- PA10 (D2): connected to IN2 of the L293D
- PB8 (D15): I2C1 SCL, connected to the OLED
- PB9 (D14): I2C1 SDA, connected to the OLED

The GND of the board, the L293D and the motor power supply are connected together. The system clock of the STM32 is 80 MHz.

## The 3 states of the motor

The ADC has 12 bits, so the value is between 0 and 4095 (2^12 - 1 = 4095). I split this range in 3 zones:

- 0 to 1999: the motor turns BACKWARD. The screen shows "<< INAPOI".
- 2000 to 2100: the motor STOPS. This is the dead zone. The screen shows "-- STOP --".
- 2101 to 4095: the motor turns FORWARD. The screen shows ">> INAINTE".

When I turn the potentiometer further from the middle, the motor turns faster.

## Dead zone

I added a dead zone between 2000 and 2100. Without it, when the potentiometer is near the middle, the ADC can read 2045 (backward) and then 2051 (forward). The motor would change direction many times every second. The motor would shake, the L293D would get a high current at every start and the motor would make a lot of noise. With the dead zone, the motor simply stays stopped in the middle.

## PWM

I use TIM1 for the PWM signal. The timer clock is 80 MHz, the Prescaler is 79 and the ARR (Period) is 999.

PWM frequency = Timer clock / (Prescaler + 1) / (ARR + 1)

PWM frequency = 80 MHz / 80 / 1000 = 1000 Hz = 1 kHz

With ARR = 999 the timer counts from 0 to 999, so the PWM has 1000 steps. The value in the CCR1 register sets the duty cycle (how long the signal stays ON in every period):

- CCR1 = 0: the signal is always OFF and the motor stops
- CCR1 = 500: the signal is ON half of the time (50%)
- CCR1 = 1000: the signal is always ON (full speed)

## From the ADC value to the PWM value

Forward (ADC from 2101 to 4095):

PWM = (ADC - 2100) * 1000 / (4095 - 2100)

Example: for ADC = 3098, PWM = 998 * 1000 / 1995 = 500, so the speed is 50%.

Backward (ADC from 0 to 1999):

PWM = (1999 - ADC) * 1000 / 1999

Example: for ADC = 500, PWM = 1499 * 1000 / 1999 = 749, so the speed is 74%.

The speed on the screen:

Speed (%) = PWM * 100 / 1000

The calculations use whole numbers (integers), so the results are rounded down.

## OLED screen

When the board starts, the screen shows a title for 4 seconds: "Control Bidirectional Motor DC + PWM STM32".

After that, the screen shows 4 lines:

```
Viteza:  50%
[##########          ]
>> INAINTE
ADC:3098 PWM: 500
```

- line 1: the speed in percent ("Viteza" means speed)
- line 2: a bar that grows with the speed
- line 3: the direction ("INAINTE" means forward, "INAPOI" means backward)
- line 4: the ADC value and the PWM value, useful when I test the project

The texts on the screen are in Romanian, like in the video.

## How the code works

All my code is in `Core/Src/main.c`. After the start screen, the main loop repeats 4 steps:

1. `read_potentiometer()` reads the ADC value
2. `update_motor()` chooses the state and the speed, then sets IN1, IN2 and the PWM
3. `show_status_screen()` draws the information on the OLED
4. `HAL_Delay(100)` waits 100 ms

Other functions:

- `motor_forward()`, `motor_backward()` and `motor_stop()` set the IN1 and IN2 pins
- `motor_set_speed()` writes the PWM value in the CCR1 register of TIM1
- `show_start_screen()` draws the start screen

I wrote my code between the USER CODE BEGIN and USER CODE END comments. This way STM32CubeMX does not delete my code when I generate the code again from `motor_var2.ioc`.

For the OLED I used the [stm32-ssd1306](https://github.com/afiskon/stm32-ssd1306) library. Its settings are in `Core/Inc/ssd1306_conf.h`.

## How to run the project

1. Open STM32CubeIDE and import the project: File > Import > General > Existing Projects into Workspace.
2. Build the project and run it on the Nucleo-L476RG board.
3. Connect the parts like in the Pins section.

## Files

- `Core/Src/main.c`: my code
- `Core/Src/ssd1306.c` and `Core/Src/ssd1306_fonts.c`: the OLED library
- `motor_var2.ioc`: the STM32CubeMX configuration
- `Drivers`: the HAL and CMSIS files from ST
