# Buzzer test

Plays the Seven Nation Army riff on a buzzer, either when a button is pressed or when `p` is sent
in the Serial Monitor (115200 baud). It was used to check the buzzer wiring before the
"parking-sensor" beeps went into the rover firmware.

| Part | Connection |
|---|---|
| Buzzer | long leg → 100–220 Ω resistor → D4, short leg → GND |
| Button (optional) | one leg → D5, other leg → GND |

Set `BUZZER_PASSIVE` to `false` for an active buzzer (rhythm only, one tone). `SPEED_FACTOR` and
`PAUSE_BETWEEN_RIFFS` change the tempo and the pause between repeats. Some comments in the sketch
are in Russian.

Note that D5 is a motor enable pin in the final rover wiring, so run this sketch on its own.
