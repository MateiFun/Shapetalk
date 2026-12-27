# Build guide

Two gloves, sized for a 178 mm (7 inch) hand from wrist crease to middle fingertip. Build the right index finger first and prove it works before printing the rest.

> **Not built yet.** These steps come from the 3D model and a simulator. Have someone experienced check the design and wiring before you wear it.

## Print

Files are in [`print/`](print), one folder per hand, already turned the right way up. Use PETG for a glove you will wear. PLA is fine for checking fits and for the one-finger test.

| # | File | Print per hand |
|---|---|---|
| 1 | cap-index, cap-little, cap-middle, cap-ring, cap-thumb | 1 of each |
| 2 | chassis | 1 |
| 3 | forearm-box | 1 |
| 4 | forearm-lid | 1 |
| 5 | ring-14.8mm | 1 (little finger) |
| 6 | ring-16.4mm | 4 (little, ring, middle, index) |
| 7 | ring-18mm | 3 (ring, middle, index) |
| 8 | ring-20.6mm | 1 (thumb) |
| 9 | shell | 1 |
| 10 | spool | 5 |

Only the optional jaw needs supports. It prints solid, on its side. Everything else prints without them.

1. **First:** right hand only. Print the chassis, 1 spool, `cap-index`, one `ring-18mm` and one `ring-16.4mm`. Build and test that finger.
2. **Once it works:** print everything else. Left parts are mirrored, so keep each hand's parts apart.
3. **Last, if at all:** `print/right/optional-jaw`, after the bottle test in steps 31 and 32.

## Buy, for both gloves

Prices marked "Est." are guesses. The rest of the design came to about $91 a pair before shipping, of which about $40 was from listed prices in December 2026.

| # | Part | Qty | Note |
|---|---|---|---|
| 1 | Braided fishing line, 20 lb | 1 | The finger lines only, 400 mm each. Est. $10 for 150 yards. Go no stronger: a knot in it is meant to give at about 50 N, before a snag bends a finger back. |
| 2 | Cable ties, 2.5 mm wide | 4 |  |
| 3 | Capacitor, 1000 uF, 10 V | 2 | Across the servo 5 V. |
| 4 | Coin vibration motor, 10 x 2.7 mm, 3 V, with leads | 10 | One per fingertip. |
| 5 | Cotton or nylon cord, 1.2 mm | 1 | The brake cords: 250 mm each, 2.5 m in all. Kitchen string will do. Est. $3. |
| 6 | ESP32 development board, 30 pins, USB-C | 2 | One per hand. |
| 7 | Foam tape, 1 mm thick | 1 | Optional jaw: one small piece. |
| 8 | Heat shrink tube, 1.5 to 2 mm | 1 |  |
| 9 | Hook-and-loop strap, 20 mm wide | 1 | About 3 m, soft on one side and hooks on the other. Est. $5. |
| 10 | Hookup wire, 28 to 30 AWG stranded | 1 | About 16 m, in red, black and green. Est. $5 with the heat shrink. |
| 11 | Orthodontic bands, 1/4 inch, 6 oz | 1 | Optional jaw: 2 to 4 bands. All its extras come to about $0.25 used, or $5 to $8 as whole packs (est.). |
| 12 | Perfboard 50 x 70 mm | 2 |  |
| 13 | PETG filament | 1 | About 330 g for both gloves. One color is cheapest. Est. $7 of a roll. |
| 14 | Potentiometer WH148, B10K linear, 6 mm knurled shaft, 15 mm long, with washer and nut | 10 | The finger sensors. |
| 15 | PTFE tape | 1 | Optional jaw: a short strip, where the line rubs your knuckle. |
| 16 | Right-angle pin header, 0.1 inch, 40 pins | 1 | Two strips of 15 for the servo plugs. Est. $1. |
| 17 | Rosin-core solder, 0.8 mm | 1 | If you don't have some already. |
| 18 | Servo SG90, 9 g, with horn and screws | 10 | One per finger. |
| 19 | Soft elastic, 5 mm wide | 1 | Optional jaw: 100 mm, for the strap under the finger. |
| 20 | Solid stretch cord, 1 mm | 1 | Rewind cords and servo loops, about 3 m. Small rubber bands will also do. Est. $4. |
| 21 | Thin stretch fabric glove, one pair | 1 | Sized for a 178 mm hand. |
| 22 | ULN2003A driver chip | 2 | Drives the vibration motors. |
| 23 | USB data cable to fit your board | 2 | Charge-only cables won't work. You may own these. |

## Tools

- Any filament printer with a bed of 120 mm × 120 mm or more
- Soldering iron
- Wire strippers and cutters
- Multimeter
- 1.5 mm drill bit
- 2.5 mm hex key
- Small cross-head screwdriver
- Scissors
- Computer with Arduino IDE

## Wiring

| # | Finger | Sensor GPIO | Servo GPIO | Motor GPIO (to ULN2003A) |
|---|---|---|---|---|
| 1 | Thumb | 36 | 33 | 23 |
| 2 | Index | 39 | 25 | 22 |
| 3 | Middle | 34 | 26 | 21 |
| 4 | Ring | 35 | 27 | 19 |
| 5 | Little | 32 | 13 | 18 |

- Sensors go across 3V3 and GND, never 5 V.
- Servos, motor positives, ULN2003A pin 9 and the capacitor plus side go to 5 V.
- All grounds join, including ULN2003A pin 8 and the capacitor's striped side.

## Before you start

- **Order the electronics, about $58.** For both gloves, before shipping. Prices seen December 2026; "est." is a guess. 1. 10 SG90 servos: $15.10 (Waveshare) 2. 2 ESP32 boards: $13.82 (eBay) 3. Perfboards, capacitors, pins, wire: $10 est. 4. 10 coin vibration motors: $8 est. 5. 10 B10K potentiometers: $6.35 (eBay) 6. 2 ULN2003A chips: $4.32 (DigiKey) Choose potentiometers that turn freely.
- **Get the rest: $91 a pair in all.** 1. 20 lb braided fishing line: $10 est. 2. PETG filament, only what you use: $7 est. 3. Hook-and-loop strap, 20 mm: $5 est. 4. 1 mm solid stretch cord: $4 est. 5. Thin stretch gloves, one pair: $4 est. 6. 1.2 mm cotton or nylon cord: $3 est. These come to $33. Both lists: about $91 a pair, or $45 a hand. Kitchen string, old gloves and rubber bands would save up to $11.
- **Load the software on both boards.** In Arduino IDE, add the ESP32 boards package (3.x) and pick ESP32 Dev Module. Upload haptic_glove.ino to one board and label it RIGHT. Set RIGHT_HAND to 0, upload to the other and label it LEFT. Open Serial Monitor: 115200 baud, newline. Type hello and it should name its hand.

## Steps

### 1. Clear the small holes

Start with the right glove and just its index finger.  
Twist a 1.5 mm drill bit by hand through the front eyes and the five cord eyes.  
A scrap of line should slide through without catching.  

### 2. Solder the wiring board

Fit the ESP32, ULN2003A, capacitor and 15 right-angle pins (five servo plugs) to the perfboard.  
5V (or VIN) pin: every servo's 5 V, ULN2003A pin 9, capacitor +.  
GND pin: every servo's ground, ULN2003A pin 8, the capacitor's striped side.  
The capacitor can burst if it's in backward.  

### 3. Wire the signal pins

GPIO for sensor, servo, motor:  
1. Thumb: 36, 33, 23
2. Index: 39, 25, 22
3. Middle: 34, 26, 21
4. Ring: 35, 27, 19
5. Little: 32, 13, 18
36 and 39 may be marked VP and VN.  
Motor GPIOs go to ULN2003A pins 1 to 5, in that order. Pins 16 to 12 then feed the motors.  

### 4. Check the board before power

Unplugged, test with a multimeter: 5V to GND and 3V3 to GND must not stay connected. A brief beep is the capacitor.  
Plug in USB. 5V should read 4.5 to 5.2 V, and 3V3 about 3.3 V.  
Unplug before you add anything.  

### 5. Solder the index sensor's leads

Cut three 250 mm wires. Hold the sensor with its legs up and its shaft toward the thumb.  
Leg nearest the fingertips: 3V3, red.  
Middle leg: GPIO 39, green.  
Leg nearest the wrist: GND, black.  
The same rule fits every finger on both hands.  

### 6. Knot the line and stretch cord

Cut 400 mm of fishing line and 150 mm of stretch cord.  
Line: in through the small hole in the spool's outer groove. Tie it round a 5 mm stub of paper clip inside the hollow.  
Stretch cord: in through the larger hole beside the small hub. Knot it inside too.  
Tug both hard.  

### 7. Set the sensor's nut

Snap off the small tab beside the sensor's neck with pliers.  
Put its washer and nut on. Slide its neck into the slot in the chassis, with the rib between the sensor and the washer.  
Turn the nut until it takes a firm push to slide down. That grip is what stops the sensor turning.  
Lift it out without moving the nut.  

### 8. Push the spool onto the sensor

Look at the shaft end, legs at 12 o'clock.  
Right glove: turn the shaft fully counterclockwise, then back about 10°. Push the spool on with its small nose at 7 o'clock.  
Left glove: fully clockwise, back 10°, nose at 5 o'clock.  
Stop with a 2.5 mm hex key just fitting between the sensor and the spool.  

### 9. Wrap the brake cord

Cut 250 mm of cotton or nylon cord. Fishing line is too slippery here.  
Knot one end. Feed the other through the eye behind the spool, from the wrist side.  
Wind it 1 1/2 turns round the wide middle drum: under, up the front, over, once more round, and off the top toward the wrist.  

### 10. Drop the spool and sensor in

Wind the fishing line in its groove: up the front, over, down the back, then forward underneath.  
Push the spool and sensor down together, with the rib between the sensor and its washer. Thread the line out of the front eye.  
Turn the spool both ways. Its nose should hit the block before the sensor stops. If not, move the spool one notch on the shaft.  

### 11. Tighten the rewind cord

Run the stretch cord back along its channel to the slit at the wrist.  
Pull until the spool springs back to its stop, and pinch the cord in the slit.  
Hang 160 g on the fishing line (32 US nickels in a bag). The spool should only just start to turn.  
Knot the end.  

### 12. Drop in the index servo

Shaft toward the wrist, lead out through the rear opening.  
Drive one of its ear screws into the rear ear. Save the other one: the spares hold the shell and lid.  
Plug it in: brown to GND, red to 5 V, orange to GPIO 25.  

### 13. Fit the servo's arm

Snip the single arm just past the hole 8 mm from its center.  
Plug in USB and type: fingers index  
Then type: jog index 20  
Press the arm on, pointing at the fingertips but 20° toward the little finger. Screw it down.  
Type: jog index 60. It should swing toward the little finger. If not, type flip and refit the arm.  

### 14. Tie the brake to the servo

Type: jog index 20. Tie the brake cord to the arm's 8 mm hole through a 20 mm loop of stretch cord, just slack.  
Type jog index 25, then 30, and so on. When the loop goes taut, type: touch  
Retie it if that isn't between 30 and 40.  

### 15. Weigh the index brake

Hold the chassis down at a table's edge with the line hanging over.  
Hang a full half-liter water bottle (about 520 g) just above a chair or box.  
Type: weigh index 520  
It eases the brake off until the bottle slips, then saves the result.  
If it slips straight away, hang 400 g and type that weight instead.  

### 16. Test one finger on your hand

Put on the fabric glove, strap the chassis on, and add the index cap and 2 rings, eyes up.  
Thread the line through both rings. With the hand flat, pull it 5 mm out from rest and tie a loop there that hooks on the cap.  
Type cal and follow the buzzes. Type rewind, make a fist, then open your hand.  
Type: obj index 0.5 4. Curl your finger. It should stop about halfway and open freely.  
Go on only when it does.  

### 17. Check that you can get free

With the finger held, pull out the USB plug. Your hand should still open.  
Flick the loop off the cap with your other hand, and slide the glove off.  
If anything sticks, fix that first: free the spool, or make a bigger loop.  

### 18. Add the other four spools

Same steps, rear row first: little, middle, thumb, then ring.  
Thread each brake cord and stretch cord before that finger's servo goes in.  
The thumb's line goes round the smooth post and out past the edge, not through a front eye.  
Tuck the sensor leads into the trough on the little finger's side.  

### 19. Add the other four servos

One screw each in the rear ear.  
For each finger, use its name in: jog, touch and weigh.  
Unplug the USB before you connect or move a wire.  

### 20. Put a motor in each cap

Stick a coin in the pocket inside the cap, leads out through the groove. Do all five. The picture skips the index cap.  
Solder on thin wire long enough to reach the forearm, with a loose curve over each joint. Cover the joints with heat shrink.  
Red goes to 5 V. The other lead goes to that finger's ULN2003A output.  

### 21. Set the board in its box

Rest the board on the four pads, USB toward the elbow.  
Put cable ties through the slot pairs, round the hand leads at the front and the USB cable at the back. A tug should then pull on the box, not on the solder.  

### 22. Run the leads to the box

Join the five red sensor leads to 3V3 and the five black ones to GND. Greens go to their GPIOs.  
Leave a slack loop at the wrist, so it can bend fully.  
Repeat the multimeter check, then plug in and type: buzz * 0.8 300  

### 23. Close the box

Hook the lid in at the front, lower the back, and drive in one spare ear screw.  

### 24. Screw on the shell

Lower it over the works. The thumb's line leaves through the side notch.  
Drive four spare ear screws into the sides. Stop when they're snug.  
Turn every spool: nothing should rub.  

### 25. Put the glove on

Cut 20 mm straps for the palm, the wrist and two round the forearm. Keep them loose enough to pull off by hand.  
Clip on two rings a finger and one on the thumb, eyes up, and push on the caps. The index cap is drawn just above its finger.  
Hand flat, tie each line's loop 5 mm out from rest.  

### 26. Set up the whole glove

Type fingers * so it uses all five. Type cal: hold your hand flat, then make a fist when it buzzes twice.  
Do jog and touch for each finger that you haven't done.  
Type rewind. Make a fist, then open your hand.  
Unhook each line in turn and weigh it: weigh thumb 520, and so on.  

### 27. Squeeze a virtual ball

Type demo and close your hand. Each go gives a different ball.  
For your own software, run: pip install pyserial, then python glove.py. Its first lines show how to set each finger's contact point and stiffness.  
It should let go by itself if your program stops.  

### 28. Build the left glove's works

Same steps, mirrored. The nose sits at 5 o'clock on this hand.  
Use the board labeled LEFT and the same pins.  
If the servo arms swing the wrong way, type flip and refit them.  

### 29. Wire and close the left glove

Repeat the multimeter check before you plug it in.  
Try each spool, servo and motor before the lid and shell go on.  

### 30. Put both gloves on

Set up the left glove as you did the right: cal, jog and touch, rewind, weigh, demo.  
Each glove has its own USB cable. If a board restarts when several fingers brake at once, use a powered USB hub.  

### 31. Optional: try the bottle test

The jaw holds its pad off your skin until the brake grabs. First find out if you'd feel that. You need a helper.  
Cut a 12 mm strip from a soda bottle, tape its edges and bend it into a U.  
Lay your hand palm down, one fingertip past the table's edge. Hang the U under it by string that runs over a ruler to a zip bag with 100 ml of water.  

### 32. Do 20 blind tries

Shut your eyes. Your helper lowers the bag, and the strip presses up.  
A: it starts 1 to 2 mm clear. B: it already touches lightly.  
Play A and B in random order and say which felt more like touching something. Do 20 pairs, half of them with 270 ml.  
Carry on if A wins 15 or more. If not, stop here and keep the plain cap.  

### 33. Move the motor to the jaw's shell

Print the jaw and its shell now. Unplug the USB.  
Take off the index cap and keep it. It goes straight back on if you don't like the jaw.  
Peel out the motor and stick it in the pocket in the shell's roof, leads back along the groove.  
Line the inside of the shell's tip with 1 mm foam.  

### 34. Slip the jaw onto its pins

Do this off your hand.  
Tip the pad down and bring the jaw over the tip of the shell. Slide it back past the motor's hump, then drop its two slots onto the pins.  
It should swing freely by about 16° and stop at both ends. Sand any spot that rubs.  

### 35. Hook on the two bands

Stretch an orthodontic band on each side, from the jaw's rear peg to the shell's front peg. They hold the pad open.  
Hold the shell with its tip up and hang a bag of water from the jaw's hook. The pad should first move at about 340 ml.  
If it moves sooner, add a band. If later, use lighter ones.  
Leave the rewind cord as it is.  

### 36. Put the jaw on your finger

Thread 5 mm soft elastic through both side slots, to pass under your finger. Tie it loose enough to pull off by hand.  
Push your finger in through the jaw. The pad should sit about 1.5 mm clear of your skin.  
Stick PTFE tape where the line rubs your last knuckle.  
Slip the line's loop into the hook from the front. Hand flat, retie it if it's now tight or slack.  

### 37. Check it before you use it

Power off: flick the loop off, then pull the shell off. Both should be easy.  
Close your hand slowly: the pad should stay clear. Spread your fingers for a tight fist, as the jaw is 25 mm wide.  
Power on, type: obj index 0.5 4. The pad should land as the brake holds. It uses up 1.2 mm of line, so set the index to brake that much sooner.  
Stop if your fingertip goes numb, pale or cold.  
