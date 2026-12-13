# Rotary inverted pendulum wiring

Open [furuta-wiring.fzz](furuta-wiring.fzz) in Fritzing and select **Breadboard** for the [component layout](furuta-wiring.svg). Wago 1 supplies 12 V and ground to the L298N, Omron encoder, and buck input. The buck output feeds Wago 2’s two inputs for separate 5 V and ground distribution. The motor winding, control signals, and both A/B encoder pairs are wired. The GA25-370 uses a representative six-wire gearmotor part.

| Function | Connections |
| --- | --- |
| Motor control | Uno D6 PWM → L298N ENA, D7 → IN1, D8 → IN2 |
| Motor winding | L298N OUT1 → GA25-370 M1, OUT2 → M2 |
| Arm feedback | Built-in motor encoder A → Uno D2, B → D3 |
| Pendulum feedback | Omron black (A) → Uno D4, white (B) → D5 |
| 12 V power | Battery positive → Wago 1 red input (pin 10). Red outputs 1–3 connect to L298N 12V/VS, Omron brown (VCC), and buck IN+, respectively. Battery negative → Wago 1 blue input (pin 9) |
| Logic power | Buck OUT+ → Wago 2 red input, OUT− → Wago 2 blue input. Wago 2 red outputs 1 and 2 feed Uno 5V and built-in encoder VCC. Adjust and verify 5.0 V across Wago 2 before connecting loads. Disconnect USB and other Uno power inputs when feeding the Uno’s 5V pin. Wago 1’s red bus carries 12 V |
| Common ground | Wago 1 blue output 5 → L298N GND, blue output 6 → buck IN−, and blue output 8 → Omron blue (0 V). Wago 2 blue outputs 5 and 6 → Uno GND and built-in encoder GND, respectively |

The Omron E6B2-CWZ6C accepts a 12 V supply and has NPN open-collector A/B outputs. Enable `INPUT_PULLUP` on D4/D5 for initial tests so both signals rise to the Uno’s 5 V logic level. If you need external pull-ups for clean edges, connect them to 5 V. The diagram leaves the optional orange index lead and shield open. For the physical cable shield, follow Omron’s separate ground termination guidance. [Omron datasheet](https://www.ia.omron.com/data_pdf/cat/e6b2-c_ds_e_6_3_csm491.pdf?id=487)

- Remove the L298N **ENA** jumper to use PWM on D6. This sketch uses external 5 V logic from the Uno. Verify that removing the **5V-EN** regulator jumper makes your module’s **5V** screw terminal a logic input before connecting it. Channel B is unused. [L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf) · [Project driver module](https://www.ram-e-shop.com/shop/kit-l298-red-l298-module-red-board-dual-h-bridge-motor-driver-using-l298n-7084)
- Confirm the built-in motor encoder’s wire functions, supply rating, and output type before connecting its power. Check the 5 V load against the available logic-supply current.
- With power off, verify each Wago pole’s terminal continuity, the common ground through the buck module, and the absence of shorts between the positive supply buses and ground. Use one wire per occupied terminal.
- Update the firmware pin map before use. The parameter-estimation sketch uses D18/D19 for its single encoder, while the Uno R3’s dedicated external interrupts are on D2/D3. This diagram uses D2/D3 for the motor encoder and D4/D5 for the pendulum encoder. Use pin-change interrupts for the D4/D5 channels. [Arduino Uno R3 pinout](https://docs.arduino.cc/static/c57a658e0f7afad334f6f73e82dfd83d/A000066-full-pinout.pdf) · [Arduino interrupt reference](https://docs.arduino.cc/language-reference/en/functions/external-interrupts/attachInterrupt/)
