# tuya_rf
Custom component to integrate a tuya rf433 hub into esphome.

The tuya device I'm using is a Moes ufo-r2-rf, it's both an IR and RF bridge.

It uses a [CBU module](https://docs.libretiny.eu/boards/cbu/) (BK7231N) and an [SH4 RF module](https://developer.tuya.com/en/docs/iot/sh4-module-datasheet?id=Ka04qyuydvubw) (which appears to be using a CMT2300A).

For more hardware details see [this forum post](https://www.elektroda.com/rtvforum/topic3975921.html).

There are several devices using the same CBU/SH4 combo.

What you get in ESPHome:

- the codes of your 433MHz remotes, in the log and in automations: one for each press, also in a
  noisy room (see [how much better](#how-much-better) than before, on a simulated radio and
  on real hardware)
- those codes sent again from Home Assistant
- [the frequency of a remote](#finding-the-frequency) that isn't on 433.92MHz, by holding its button
  for 8 seconds
- how strong a remote comes in, as a [sensor](#sensors)

## quick start

1. Add this to the YAML of your hub (built with ESPHome 2026.11; `tuya.yaml` is a complete example).
   `OWNER` is the one in the address of the page you are reading, `BRANCH` the one shown above the
   list of files: other copies of tuya_rf may not have what is described here.

    ```yaml
    external_components:
      - source: github://OWNER/tuya_rf@BRANCH
        components: [tuya_rf]

    bk72xx:
      board: cbu

    logger:

    tuya_rf:
      id: rf
      dump: raw
    ```

2. Look at the log and press a button of your remote:

    ```
    [I][tuya_rf]: Code received: 66 timings, confirmed by 2 equal frames, 433.92 MHz, -50 dBm, 56 dB above the noise
    [I][remote.raw]: Received Raw: -6042, 1105, -380, 1105, -380, 380, -1105, 380, -1105, 380, -1105, 380,
    [I][remote.raw]:   -1105, 380, -1105, 380, -1105, 1105, -380, 380, -1105, 380, -1105, 1105, -380, ...
    ```

3. Copy the numbers to send that code from Home Assistant. A long code goes on in the next lines: take
   all of them, up to the last number:

    ```yaml
    button:
      - platform: template
        name: "Fan"
        on_press:
          - remote_transmitter.transmit_raw:
              transmitter_id: rf
              code: [-6042, 1105, -380, 1105, ...]  # all of them
              repeat:
                times: 7
                wait_time: 0s
    ```

4. Or let the remote do something in Home Assistant:

    ```yaml
    binary_sensor:
      - platform: tuya_rf
        receiver_id: rf
        name: "Fan button"
        raw:
          code: [-6042, 1105, -380, 1105, ...]
        filters:
          - delayed_off: 200ms
    ```

Nothing in the log? See [if a remote isn't received](#if-a-remote-isnt-received).

## about the hardware

My code is based on the remote_receiver/remote_transmitter components, adding the initialization sequence to put the CMT2300A in direct RX or TX mode.

The transmitter works, I got the codes using the original firmware and the tinytuya [RFRemoteControlDevice.py](https://github.com/jasonacox/tinytuya/blob/master/tinytuya/Contrib/RFRemoteControlDevice.py), the gencodes.py script uses the data to generate the `remote_transmitter.transmit_raw` codes.

The codes have been captured from a ceiling fan remote, the only rf remote I have.
I also used the codes dumped from the receiver to confirm that they also
work.

The receiver (both ir using the standard remote_receiver and rf using this component) needs [this change](https://github.com/libretiny-eu/libretiny/pull/290) in libretiny, which is part of it since September 2024: any current ESPHome has it.

For the IR part (to be used with the standard remote_receiver/remote_transmitter) the receiver is on P8 and the transmitter on P7.

Keep in mind that the CMT2300A cannot transmit and receive at the same time, so it is normally set in RX mode (unless the receiver has been disabled). To transmit a code the CMT2300A is switched
to TX mode, the code is sent, then it is switched back to RX mode (or to standby if the receiver has been disabled).

## sending

Two remotes at once and neither is understood, so a send first waits until no other one is heard, for
`wait_for_quiet` at most. Everything else in the device waits as well while a code is sent.

Interrupts are off only from 1 ms before the first pulse of a frame to its last, where the timing has to
be exact. In the rest of a pause WiFi can work. The pause keeps its length, unless WiFi needs more than
2 ms at a time; it is never shorter. For that a code should start or end with its pause, as every code in
the log does.

With the logger at `DEBUG` every send says how long it waited, and how long the radio took to
switch from receiving to sending.

## code polarity

Codes follow the remote_base convention: a positive value is a mark (carrier on), a
negative one a space (carrier off). Dumped codes, `transmit_raw` and the protocol
actions (`transmit_rc_switch_raw`, ...) all use it.

Earlier versions used the opposite sign for both sending and dumping, so their own
dumps replayed correctly but protocol actions and codes from other sources went out
inverted. Codes written for those versions must have every sign flipped (the examples
in tuya.yaml and the output of gencodes.py are already converted).

The "start pulse" and "end pulse" in the filtering below are the long gaps (carrier
off) between frames.

## rf filtering

While no remote is sending, the CMT2300A hands over demodulated noise: random pulses,
all the time. This is how a code is told from it:

1. a spike shorter than `filter` is dropped and the pulse it interrupted goes on.
2. a gap between `start_pulse_min` and `start_pulse_max` separates two frames, and a silence starts
   one. Remotes repeat their frame for as long as the button is held.
3. as soon as two frames are equal the code is taken, usually while the button is still
   held. Noise may hide where the first one starts, its end is enough. The widths are averaged, so you get `380` and `1105` instead of `355, 406, 389, ...` and `1145, 1079, 1094, ...`.
   The radio also makes pulses shorter and pauses longer, more so with a weak signal. Where a remote uses
   the same two lengths for both, that is put right, so a code sent again is closer to the remote's own.
4. a frame that came only once is taken at the end of the press if there is no doubt about it: it
   has the remote's own gap before and after it, no odd pulse in it, and nothing else in the press
   contradicts it. A button released in the middle of a frame gives no code rather than half a one.
   15 dB or more above the noise the last frame of a press will do as well, followed by a longer pause
   than the remote's own, if it holds whole bytes: the radio often gives only noise for the first frame
   or two of a short press.
5. what doesn't look like a code has to come twice in a row: a code uses one or two pulse widths
   and one or two gap widths over and over, noise uses all of them and doesn't repeat itself.
   Anything with fewer than 7 pulses is dropped.
6. one press gives one code, however long the button is held. Another code in the same press has to
   come three times: some remotes send one when the button is released, while two of the same damaged
   frames are only noise. Sending a code in between, as an automation may do, doesn't start a new press, and neither does
   another sender that drowns the remote for up to 1.5 s. A gap of `end_pulse` ends the press, so two
   quick taps are two codes.

### if a remote isn't received

1. Turn the receiver on (`receiver_disabled: false`, or the `tuya_rf.turn_on_receiver` action: the
   example `tuya.yaml` starts with it off) and set `dump: raw`, or nothing shows in the log.
2. Still nothing: the remote may use another frequency. [Look for it](#finding-the-frequency) around
   433MHz first, then around 315MHz (cars, garages, older alarms).
3. Hold the button and look for `Something 40 dB above the noise was heard, but no code in it`. The
   remote is heard, but not understood: it may pause longer than 50 ms between its frames, then set
   `end_pulse: 150ms`, or shorter than 6 ms, then set `start_pulse_min: 4500us`. Or it sends fewer
   than 7 pulses, one longer than 20 ms, or a different code every time, which this component can't
   receive.
4. `Code ignored` in the log: the remote is weaker than your `min_snr` allows.
5. If it is received, but not every time: it is too close to the noise. The log says how far above it
   is; bring the hub closer.

Two codes for one press: there is a gap of more than 6 ms inside the remote's frame. Set
`start_pulse_min` above it, e.g. `8ms`.

### if codes come that nobody sent

- While a button is held: `min_repeats: 3`.
- Out of nowhere: `min_repeats: 2`, and `min_snr: 10dB` if that isn't enough.

## configuration variables

You can use the same configuration variables of the [remote_transmitter](https://esphome.io/components/remote_transmitter) and of the [remote_receiver](https://esphome.io/components/remote_receiver) (with the exception of the pin, here you can set the tx_pin and the rx_pin, but if you don't set them the defaults are used, idle also isn't used).

| variable | default | description |
|--|--|--|
|receiver_disabled|false|set it to true to disable the receiver|
|buffer_size|1000b|receive buffer in entries of 4 bytes (not bytes as in remote_receiver), at least 64. It holds what arrives while the rest of the device is busy, it doesn't limit the length of a code|
|frequency|433.92MHz|rf frequency used both to transmit and receive, see [frequency](#frequency)|
|tx_pin|P20|pin used to transmit data. Don't set `inverted:` on it: the driver handles the module's signal polarity itself|
|rx_pin|P22|pin used to receive the data. Don't set `inverted:` on it either|
|filter|50us|spikes shorter than this are dropped, at most 1ms. Up to half the shortest pulse of your remotes is fine, e.g. 150us|
|start_pulse_min|6ms|the minimum duration of the starting pulse, the gap between two frames. No gap inside a code may be this long|
|start_pulse_max|just below end_pulse|the maximum duration of the starting pulse, must be greater than start_pulse_min|
|end_pulse|50ms|the minimum duration of the ending pulse, must be greater than start_pulse_max|
|min_repeats|1|equal frames needed for a code. With 1, two, or a single one without any doubt at the end of the press. With 2, always two|
|min_snr|0dB|ignore codes less than this above the noise. 0 takes all|
|wait_for_quiet|200ms|how long a send waits at most for another remote to finish, up to 1s. 0ms sends at once. Only while the receiver is on|
|bandwidth|100kHz|how far off the frequency a remote may send: `50kHz`, `100kHz` or `200kHz`, see [bandwidth](#bandwidth-and-short-pulses). Receiving only|
|short_pulses|false|set it to true for remotes with pulses of about 250 µs that are far away. Needs longer presses, see [short pulses](#bandwidth-and-short-pulses)|
|sclk_pin|P14|clock of the spi communication with the CMT2300A|
|mosi_pin|P16|the bidirectional data pin of the spi communication|
|csb_pin|P6|spi chip select pin to read/write registers|
|fcsb_pin|P26|spi chip select pin to read/write the fifo. The fifo is not used, but the pin is held high (deselected) during register access, so it must be the right pin|

Of `sclk_pin`, `mosi_pin`, `csb_pin` and `fcsb_pin` only the number is used. Before, `start_pulse_max` was
10ms.

## frequency

The CMT2300A can work in these bands: 126.33-170MHz, 189.5-340MHz, 379-510MHz and 758-1020MHz, the registers
are calculated following the CMOSTEK application note AN199 (rf frequency calculation guide) and they give
exactly the same values as the RFPDK tool.

Keep in mind that the antenna matching network on the board is optimized for 433.92MHz, so other frequencies
(e.g. 315MHz) should work but the range will probably be reduced.
The PA power registers are adjusted for the 280-340MHz band (values taken from an RFPDK 315MHz export),
the other bands use the same PA settings of 433.92MHz.

## actions

Since the receiver is mostly useful to learn new buttons, it's better to
leave it off and turn it on only when you want to start learning.
`tuya_rf.turn_on_receiver` turns the receiver on, `tuya_rf.turn_off_receiver` turns it off.
`tuya_rf.set_frequency` and [`tuya_rf.find_frequency`](#finding-the-frequency) are below.
Only one tuya_rf is possible, so there is no need for a `receiver_id`.

The frequency can also be changed at runtime with the `tuya_rf.set_frequency` action
(the receiver, if active, is restarted on the new frequency):

```yaml
button:
  - platform: template
    name: "switch to 315MHz"
    on_press:
      - tuya_rf.set_frequency:
          frequency: 315MHz
```

`frequency` can also be a lambda returning the frequency in Hz.

### finding the frequency

Many remotes don't send on 433.92MHz. `tuya_rf.find_frequency` listens on one frequency after
the other while you hold a button of the remote, and goes to the one where it was strongest:

```yaml
button:
  - platform: template
    name: "find the remote's frequency"
    on_press:
      - tuya_rf.find_frequency:
```

```
[I][tuya_rf]: Looking for a remote from 433.00 to 434.80 MHz: hold its button for 8 s
[D][tuya_rf]:    433.20 MHz  -98 dBm ##
[D][tuya_rf]:    433.30 MHz  -58 dBm ################
[D][tuya_rf]:    433.40 MHz  -50 dBm ##################
[D][tuya_rf]:    433.50 MHz  -50 dBm ##################
[D][tuya_rf]:    433.60 MHz  -81 dBm ########
[I][tuya_rf]: Remote heard at about 433.45 MHz: -50 dBm, 56 dB above the noise
[I][tuya_rf]: Using 433.45 MHz until the next restart; set `frequency:` to keep it
```

| variable | default | description |
|--|--|--|
|from, to|433.0MHz, 434.8MHz|the range, both in one of the bands of the CMT2300A. Make it at least 1MHz wide: what is quiet in it is taken for the noise|
|step|100kHz|at least 8 and at most 100 steps in the range. The result is good to about half a step|
|duration|8s|hold the button for at least 3 s of it, better all the time. Shorter signals, as from a sensor, are not taken for the remote|
|tune|true|listen (and send) on the frequency found, until the next restart. If the receiver is off it stays off|

For a remote on 315MHz:

```yaml
      - tuya_rf.find_frequency:
          from: 314MHz
          to: 316MHz
```

Nothing is received during the search. A send, `turn_on_receiver`, `turn_off_receiver` and
`set_frequency` end it.

## sensors

```yaml
sensor:
  - platform: tuya_rf
    signal_strength:   # of the last code, in dBm
      name: "RF signal strength"
    snr:               # how far that was above the noise, in dB: what min_snr is compared with
      name: "RF signal to noise"
    noise_floor:       # in dBm, once a minute while the receiver is on
      name: "RF noise floor"
```

A remote close by comes in 40 dB or more above the noise. Below about 10 dB codes start to get lost,
below 12 dB if the remote's pulses are very short (250 µs). At that edge a wrong code can come through:
`min_repeats: 3` stops nearly all of them.

## bandwidth and short pulses

Made-up buttons sent from one hub to another, codes received of 72 presses (84 in the last two columns).
"Weak" is six levels from about 15 dB above the noise down to nothing, "off" is a sender 100 kHz
beside the frequency, from full power down. One run each, so a few presses more or less mean nothing.

|setting|weak, 250 µs|weak, 400 µs|off, 250 µs|off, 400 µs|2 frames, 250 µs|2 frames, 400 µs|
|--|--|--|--|--|--|--|
|`bandwidth: 50kHz` (before)|28|59|2|11|37|75|
|`bandwidth: 100kHz` (default)|13|50|17|32|46|71|
|`100kHz`, `short_pulses: true`|54|44|37|34|15|12|
|`200kHz`, `short_pulses: true`|-|-|60|49|-|-|

- All your remotes on one frequency, set with `find_frequency`: `50kHz` reaches a little further.
- `200kHz` is for remotes far off the frequency. It let 6 wrong codes through, the others at most 1.
- `short_pulses` hears weak 250 µs remotes much better, but misses most presses of only two frames. Hold
  the button a little longer.

## when the radio stops

Every 5 seconds the receiver is checked, and restarted if the CMT2300A isn't in receive mode (it
forgets everything when its supply dips). If that fails it is tried again every 60 seconds. Going
from receiving to sending and back needs no reset; a radio that lost its settings or refuses gets one,
and the receiver goes on afterwards either way. Failures are logged and show as the component's
warning status. A radio that isn't found when the device starts needs a restart.

## how much better

`bash tests/demo.sh` shows it without a radio at hand (it needs g++):

```
Simulated: one minute of noise (1.2 s recorded from a module, in a loop) and one press
of a button, 10 dB above the noise.

  The old receiver logs 6 codes:
    -8910 281 -1313 344 -4283 736 -322 1663       ...  noise
    -8910 281 -1313 344 -4283 736 -322 1663       ...  noise
    -6080 1088 -416 320 -1184 352 -1152 320       ...  the button, 1 of 65 pulses wrong
    -6909 313 -438 775 -3574 209 -3574 365        ...  noise
    -9129 344 -3193 2370 -50000                   ...  noise
    -7727 396 -780 2294 -644 374 -1441 373        ...  noise

  The new receiver logs 1 code:
    -6112 1081 -431 328 -1171 328 -1171 328       ...  the button
```

`bash tests/bench/run.sh` measures it, with both receivers on the same pulses:

<!-- bench:start -->
![Button presses received at falling signal levels](docs/receiver-bench.svg)

A ceiling fan remote, 400 short presses (0.4 s) at each level:

|signal over noise|received, old|received, new|wrong codes per 100 presses, old|new|code comes after, old|new|
|--|--|--|--|--|--|--|
|30 dB|100 %|100 %|0|0|471 ms|111 ms|
|14 dB|100 %|100 %|0|0|468 ms|111 ms|
|12 dB|80 %|100 %|20|0|468 ms|112 ms|
|10 dB|16 %|100 %|84|0|467 ms|113 ms|
|9 dB|1 %|100 %|99|0|467 ms|124 ms|
|8 dB|0 %|89 %|100|6|-|169 ms|
|7 dB|0 %|22 %|100|12|-|223 ms|

Short taps, released anywhere between one and four frames, from a remote that stops there and then.
A code takes two whole frames, so the shortest taps give nothing. In this model a remote that sends
exactly two
is received in 99 % of presses at 30 dB and 89 % at 9 dB (old: 100 % and 7 %).

|signal over noise|old: right|wrong|nothing|new: right|wrong|nothing|
|--|--|--|--|--|--|--|
|30 dB|12 %|88 %|0 %|72 %|0.2 %|28 %|
|12 dB|12 %|88 %|0 %|72 %|0 %|28 %|
|9 dB|0.5 %|100 %|0 %|73 %|0.2 %|26 %|
|8 dB|0 %|100 %|0 %|49 %|3.5 %|48 %|

A button held for 4 seconds in heavy noise can still give a wrong code next to the right one: 1 in
100 presses at 9 dB, 26 at 8 dB. With `min_repeats: 3` it is 1 and 16.

Nobody sending: 0 codes in 24 simulated hours, 10,867 with the old receiver. The noise is put together
at random from 913 pulses (1.2 seconds) recorded from a real module, which is all there was, with a
silence of about 90 ms every few seconds: that is what made the old receiver take noise for a code.

19 recordings of real remotes from [rtl_433_tests](https://github.com/merbanan/rtl_433_tests), 20 times each with noise added
(`tests/bench/recordings.txt` says which and how to repeat it):

|signal over noise|received, old|received, new|
|--|--|--|
|30 dB|21.1 %|94.7 %|
|20 dB|21.1 %|94.7 %|
|16 dB|19.5 %|96.1 %|
|14 dB|13.7 %|96.6 %|
|12 dB|4.7 %|96.6 %|
|10 dB|0.3 %|93.7 %|
|8 dB|0.0 %|68.4 %|

The old receiver does badly here even with a strong signal: it uses the last frame of a press, and
most of these remotes stop in the middle of one. The new one gets 18 of the 19; the pulses of the
last differ too much from its reference.
<!-- bench:end -->

What this is and isn't: the signal levels come from a model of the radio
(`tests/bench/radio_model.h`) fitted to noise recorded from a real module, because the chip's
demodulator isn't documented. The difference between the two columns is the point, the dB
values won't match your room.

### on real hardware

Two Tuya S11 hubs in different rooms, one sending made-up codes to the other (T1-U, about 26 dB above
the noise), with an RTL-SDR listening to both. A weather sensor nearby sends for 0.6 s every 32 s.

|one press|presses|received|lost while the sensor sent|lost otherwise|twice or wrong|
|--|--|--|--|--|--|
|20 frames (1 s)|250|250|0|0|0|
|4 frames|320|302|10|8|0|
|3 frames|110|106|2|2|0|
|2 frames|250|177|not told apart||0|

With two frames more than every fourth press is lost: the radio often gives only noise for the first 50 ms of a
signal. That was before a single last frame counted. In the logs of 2784 made-up presses, 168 of those
missed would now give their code, none a wrong one. In a simulation with that noise, three frames
arrive in 80 % of presses instead of 55 %, and a button released anywhere gives a wrong code in less than 0.1 %.

Two real remotes, 16 buttons: 47 of 51 presses close to the hub, 68 of 69 from another room (10 to 18 dB),
and one code with a pulse missing. The receiver before this one got 20 of 35, close by. 76 taps as short as
possible, right next to the hub, once a single last frame counted: 74. The other two were turned down because
their first frame came in as one long pulse, which is no longer a reason.

Sent codes, measured with the RTL-SDR: pulses within 10 µs, pauses within 6 µs unless WiFi is busy for
more than 2 ms at a time.

## where the ideas come from

| project | what was taken | where |
|--|--|--|
|[rtl_433](https://github.com/merbanan/rtl_433)|a short dropout is put back into its pulse; pulse widths are grouped to tell a code from noise; 16 pulses for a frame nothing confirms; the noise level as a slow estimate; signal to noise as a limit|`tuya_rf_receive.h`, `tuya_rf_signal.h`|
|[esphome-nartis-rf-meter](https://github.com/latonita/esphome-nartis-rf-meter)|changing the frequency in standby by writing only the frequency registers; listening on several frequencies and comparing their strength; checking that the radio really reached receive mode|`RF_Retune()` in `radio.c`, `find_frequency`|
|[anisyanka/cmt2300a](https://github.com/anisyanka/cmt2300a)|a reset and a fresh start when the chip doesn't do what it was told; the CMT2300A datasheet and AN142 in its docs|`ensure_receiving_()`, `start()` in `radio.c`|
|[EasyCMT2300A](https://github.com/18252041625/EasyCMT2300A)|its RFPDK export names what the captured registers mean: signal strength is measured all the time, unfiltered|`RF_GetRssi()` in `radio.c`|

Only ideas, no code. Not taken: the packet engine, FIFO, sync word and CRC the last three use (these
remotes send plain on/off pulses the chip can't frame), their FSK register banks, and
rtl_433's decoders for single devices.

## development

Lint and format hooks run with [pre-commit](https://pre-commit.com):
ruff, clang-format, shellcheck, yamllint and file hygiene. The CMOSTEK-derived
radio sources are left in their original layout.

```bash
pip install pre-commit && pre-commit install
```

Tests: `bash tests/run_tests.sh` (host C++ tests), `bash tests/bench/run.sh` (the comparison above) and
`bash tests/run_config_tests.sh` (`esphome config` fixtures, needs esphome), or
`pre-commit run --all-files --hook-stage manual`. CI runs the host and config tests.
