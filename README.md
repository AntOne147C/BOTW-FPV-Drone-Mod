# BOTW-FPV-Drone-Mod
A mod about controlling a fpv drone in The Legend of Zelda : Breath of the Wild

**Early prototype.** Six real drones and a Sheikah one, flown by the real Betaflight firmware with the physics of
[libfpv](https://github.com/hammerill/libfpv). They collide with the world and are pushed around by the weather and explosions.

## Requirements
- Cemu 2.6 (Windows) using Vulkan
- Your own copy of Breath of the Wild, updated to v208. No game file is included here.
- Recommended: the FPS++ graphic pack, downloaded from Cemu. For a nicer picture, "Graphics", "Enhancements" and "Draw
  Distance" work well with the mod

## Install
1. Extract `BOTW-FPV.bat` and the `BotwFpv` folder next to `Cemu.exe`.
2. Close Cemu, then start it with `BOTW-FPV.bat`, every time. Started with `Cemu.exe`, it runs without the mod.
3. Load your game and press F7.

Cemu itself isn't modified. To remove the mod, delete the two things you extracted and
`graphicPacks/BotwFpv` in the Cemu data folder: `%APPDATA%\Cemu`, or next to `Cemu.exe` if it has a `settings.xml`.

### It doesn't work?
- **"BOTW FPV is running" doesn't appear when the game starts**: Cemu was started without `BOTW-FPV.bat`, as
  administrator, or doesn't use Vulkan (Options > General settings > Graphics).
- **It appears, but F7 does nothing**: press F7 again and read the message. On a laptop, try Fn + F7.
- Never copy the graphic pack by hand, `BOTW-FPV.bat` puts it in the right place.
- **Anything else**: open an issue with `BotwFpv/layer/BotwFpv.log`, and say what you were doing.

## Controls
Launch with F7, or with a switch of an FPV radio. The pad must be set as a "Wii U Pro Controller" in Cemu. Keys are given for AZERTY (QWERTY in brackets).
These are the default buttons and keys, see "Buttons and keys" below to change them.

| Pad | Keyboard | Action |
|---|---|---|
| | F7 | Launch the drone / stop: Link is back where he was |
| + (in flight) | F6 | Options |
| - | F7 | Stop |
| Left stick | Z S Q D (W S A D) | Throttle and yaw. Centre = hover |
| Right stick | Arrows | Pitch and roll |
| A | M | Angle (levels itself) / Acro (real freestyle) |
| X | R | Recover after a crash |
| Y | V | View from the drone / from behind |
| L | 1 | Use the chosen Sheikah power: bombs, Magnesis, Stasis, Cryonis or lightning, see "Sheikah powers" |
| R | 2 | Next Sheikah power |
| ZR | Space | Laser (hold to keep firing, Sheikah Guardian drone), or throw what the beam holds |
| D-pad left (in flight) | T | Change the ammunition of the laser |
| ZL (hold) | C (hold) | Lock the view on an enemy, with any drone |
| D-pad up / down (hold) | Page up / down (hold) | Camera tilt, smoothly, from 50° up to 90° down |
| Right stick, pressed | G | Magnetic beam: catch what is below, then let it go |
| A when the game offers something | E | Take, open, talk... if "Interactions" is on, see below |
| B (in flight) | N | Open the map: the drone waits, and the pad works in the slate, travel included. B (N) again to close it |
| D-pad right (in flight) | F9 (any time) | Start / stop recording a video |
| | F8 | With "Interactions", play as the drone (default) / as Link between two flights. Without it: Link follows the drone (default) / stays where he is, range 500 to 1000 m |

### Buttons and keys
Options > Buttons and keys shows a picture of the pad, of the keyboard or of the FPV radio (left / right), with what each button does. What you
press lights up on it, so you can see which button is which.

- Up / down selects an action, A (Enter) changes it: then press the new button, key or switch. If it already did something else, the two are
  swapped, and the page says so.
- X (Delete) leaves an action without a button. "Launch / land" always keeps one on the pad and on the keyboard.
- The keyboard also has the keys used as sticks, at the end of its list.
- The last line brings back the table above for the pad or the keyboard, or sets up the whole radio.

F6, F8 and + can't be changed. The pad's button for "Launch / land" only lands: before the flight, the game needs it.
It doesn't land either in the second that follows a dialogue, a scene, the map or a menu, where the same button is often pressed once too often: wait a moment, then press it again.

### FPV radio
Plug the radio in by USB and choose "joystick" if it asks. No setting is needed in Cemu for the radio, but keep
a pad set there. Move its sticks and it takes over from the pad; unplugged in flight, the drone hovers.

- **DJI FPV Remote Controller 3**, and radios with EdgeTX or OpenTX (RadioMaster, Jumper, FrSky...) set to the
  usual channel order (AETR): ready at once.
- **DJI RC 3**: ARM (start/stop) launches and lands, like F7. The left switch tilts the camera: hold it up or down.
  C1 uses the Sheikah power, the back button at the bottom right goes to the next one (the laser is one of them), and the top left button recovers after a crash.
  Buttons may sit elsewhere on your radio: `BotwFpv.log` has the number of each one you press.
- For real flying, set "Throttle" to "Real" in the options.
- **Any other one** seen by Windows as a joystick: Options > More settings > FPV radio, then move what it asks for.

That setup (Options > More settings > FPV radio) also chooses the switches to launch and land, change the flight mode, recover, change the view, use the Sheikah power, go to the next one, shoot the laser, change its ammunition,
lock on an enemy (for as long as it is held or on), use the magnetic beam, interact, open the map, tilt the camera both ways and record a video.
"Throttle: Real" is for sticks that stay where you leave them: down = motors idle, up = full power.

## Options
The first page has what changes often: drone, view, flight mode, collisions, weather, time of day, enemies, interactions, buttons and keys. "More
settings" has the rest: flight model, flight speed, camera tilt, field of view, maximum tilt or rotation speed, ramming, magnetic beam, Sheikah powers, which drones have the weapons, bomb power, laser power, what the laser shoots, how many shots at once, lightning power, weather effect, flight
display, stick display, display in videos, drone sounds, Link, throttle, FPV radio, stick calibration. The bottom of the menu explains the selected line.

If the drone doesn't lean as far in every direction, use "Calibrate the sticks" (for the pad only).
Settings are kept in `BotwFpv/layer/BotwFpv.ini`.

## Flight model
- **Betaflight** (default): the firmware of real FPV drones, with the motors, propellers, battery and air of
  libfpv. The battery never runs out. "Maximum tilt" and "Rotation speed" set Betaflight's own angle limit and rates.
- **Simple**: the mod's own model. A bit easier, and "Flight speed" goes from 50 to 200 %.

The camera drone always flies itself. Whenever Betaflight can't start, the simple model flies instead: the menu says so.
With "Throttle: Centre hovers" and Angle, the drone holds its height while the throttle stick is in the middle.
In a realistic crash, the mod makes the drone tumble, then Betaflight takes over again.

## Drones
Size, weight and top speed are those of real drones of each kind. In still air, with the simple model at 100 %
(Betaflight's own are close, but not the same):

| Drone | Weight | Top speed | In flight |
|---|---|---|---|
| Tiny whoop 65 mm | 25 g | 55 km/h | Fits anywhere, but the slightest wind carries it away |
| Cinewhoop 3" | 350 g | 104 km/h | Ducted propellers, smooth and slow to turn |
| Freestyle 5" (default) | 650 g | 151 km/h | Powerful and agile, the all-rounder |
| Racer 5" | 550 g | 198 km/h | The fastest and the sharpest |
| Long range 7" | 950 g | 130 km/h | Heavy and steady, slow to stop |
| Camera drone | 900 g | 76 km/h | Holds its place by itself, even in wind. No Acro mode |
| Sheikah Guardian | 600 g | 198 km/h | Ancient technology: fast, agile, steady in the wind, and armed with bombs, a laser and lightning |

## Link, the pilot
During a flight, Link wears FPV goggles and holds a radio. His thumbs move with your sticks. The game itself draws them on him, with its
light and shadows, like his own gear. Fly back to see him: he is there until
the drone is 60 m away, see "Enemies" below.

## Field of view
From 40 to 110°, measured from top to bottom, for both views. The default, 50°, is the game's own (79° from side to side). A real FPV
camera is closer to 90 or 100°. It changes while the menu is open, and the game gets its own back after landing.

## View from behind
Y (V) shows the drone from behind, a little larger than life to see it well, and the camera stays out of walls. Grass, trees and rocks in front
of the drone hide it.

The game itself casts the shadow of the drone, with the shape of each model, wherever the sun, the moon or the light of a shrine puts it, in both views.

## Sounds
Motors, wind, crashes, bombs and beeps, all made by the mod. The laser sounds like the Guardians and the lock like Link's own: the mod reads those
sounds from your own copy of the game while it runs, none is included. The game itself plays those of the lightning. The others follow the size of the drone and its power, and get
softer from behind. "Drone sounds" in the options sets their volume, or turns them off.

## Videos
F9, or the D-pad to the right in flight, starts and stops a video. It is saved in the `BOTW FPV` folder of your Videos,
as an MP4 file at up to 1080p and 60 pictures per second, with the sound of the game and of the drone. The red "REC" isn't
in it. "Display in videos" in the options chooses what is over the
picture: everything, only the sticks, the sticks and the buttons, or nothing. The flight display stays on your screen in any case, while the game's
hearts and minimap go away, unless it is "Everything", until you stop recording in flight. Count about 100 to 180 MB per minute.
Windows N needs the Media Feature Pack, and the sound needs Windows 10 version 2004 or later.

## Collisions
- **Simple** (default): the drone bounces and flies on. Blows and arrows don't move it.
- **Realistic**: a crash makes the drone tumble, lose power and fall. The harder the crash, the longer it takes
  to get control back. Weapons, arrows, thrown rocks and charging enemies send it flying, and so do
  explosions up to 12 m away. The lighter the drone, the further it goes.
- **Ground only**: the drone goes through trees, rocks, buildings, enemies and Link. Only the ground and the water stop it.
  In shrines, walls stay solid.

The drone never breaks. X (R) levels it at once.

## Weapons
Only the Sheikah Guardian drone has the bombs, the laser and the lightning. To give them to every drone, set Options > More settings >
"Weapons" to "All drones". With "Interactions" on, they all have the bombs and the runes, see below.

## Sheikah powers
L (1) uses the chosen power, R (2) goes to the next one. The flight display shows the chosen one, what it can do now, and the others next to it.

| Power | Who has it | What L does |
|---|---|---|
| Round bomb, cube bomb | Armed drones, or all with "Interactions" on, once Link has them | Drops the bomb, then detonates it |
| Magnesis | All, with "Interactions" on, once Link has it | A red beam holds a metal object where the drone looks, up to 28 m. With an enemy locked (ZL), the object goes to it. Again to let go |
| Stasis | All, with "Interactions" on, once Link has it | A yellow beam stops in time the objects it can stop in the game, up to 60 m, and enemies with Stasis+, with the game's own chains. Again to free it. 3 seconds before the next one |
| Cryonis | All, with "Interactions" on, once Link has it | A pillar of ice rises from the water where you aim, up to 45 m, three at most. It lifts what floats there, like a chest or a raft. Aim at one to break it |
| Lightning | Armed drones | Calls lightning on the drone |

The bombs, Magnesis, Stasis and Cryonis come one by one, as in the game, from the terminals of their shrines. "Sheikah powers" in the options can give all of them at once.
A frame shows what Magnesis or Stasis would take. They don't work through walls.

## Sheikah bombs
It carries both remote bombs, round and cube. The first press of L drops the
bomb, which keeps the speed of the drone; the second one detonates it, from any distance. They are the game's own
bombs, with its damage and recharge time; "Bomb power" in the options multiplies that damage, from × 0.1 to × 100. The drone goes through the bombs it dropped, so you can
let go of one in a dive, but not through their blast: with realistic collisions, stay more than 12 m away.
After landing, a bomb left far from Link vanishes. The cube is slowed down by the air more than the round one, as in the game.

## Laser
It shoots the beam of the game's Guardians from its nose. Press ZR (Space): it charges for 0.7 s
while a red line shows the aim, then shoots and cools down for 0.9 s. It goes where the drone looks: the sight on the
screen shows the point and its distance, up to 300 m, from behind too. Tilt the camera (D-pad up / down) to aim lower or higher.
It is as strong as a Guardian's and explodes on what it hits: stay away from the blast. It never hits Link.

"Laser power" in the options goes from × 0.1 to × 100, and changes what the drone shoots:

| Power | Damage | What it shoots |
|---|---|---|
| × 0.1 to × 0.25 | 5 to 13 | Arrows |
| × 0.5 to × 3 | 26 to 156 | The beam of the Guardians |
| × 5 | 260 | Ancient arrows |
| × 10 to × 100 | 520 to 5200 | The arrows of the Bow of Light |

Ancient arrows make most enemies vanish, with what they carry, as in the game. A red Bokoblin has 13 points of life. All of them come from your own game.

D-pad left (T) goes through the ammunition in flight, and the display shows its name. "What it shoots" in the options does the same.
Whatever the power, you can choose arrows, fire, ice, shock or bomb arrows, Yunobo rolled into a ball (he explodes where he lands),
the shots of the great rods (Meteor and Thunderstorm: three balls of fire or lightning; Blizzard: one of ice, which freezes
enemies), the beam, ancient arrows or light arrows. The power still changes the damage. "Default" goes back to the table above.
The arrows vanish once they have hit something, like the extra ones of a multi-shot bow.

The last one is the **boomerang**, the Lizal Tri-Boomerang: it doesn't leave, it circles the drone for 10 seconds and hits every enemy it touches, again and again. One per shot, whatever "Shots at once" says;
keep the button pressed and they follow each other, up to 8, evenly around the drone. The Laser power multiplies the 36 of the game.

"Shots at once" in the options makes it shoot 2, 3 or 5 at the same time, side by side, like a Lynel Bow. It works with everything it shoots, and
each one does the full damage.

On an FPV radio, choose a switch for it in Options > More settings > FPV radio. Without one, the laser comes
after the lightning among the Sheikah powers.

## Lightning
Choose it among the Sheikah powers with R (2), press L (1), and the drone attracts lightning. For 2.4 seconds, sparks rise from it faster and faster, as they do from Link's metal
weapons in a storm: the time to get close to your enemies. Then it strikes, in any weather. Every enemy within 15 m is hurt and thrown back:
150 points right next to the drone, 40 at the edge. The drone isn't spared either: it is thrown forward, the way its nose points, 216 km/h
faster at once. "Lightning power" in the options changes all three:

| Power | Damage, next to the drone | Reach | The drone goes faster by |
|---|---|---|---|
| × 0.1 | 15 | 6 m | 86 km/h |
| × 1 | 150 | 15 m | 216 km/h |
| × 10 | 1500 | 38 m | 540 km/h |
| × 100 | 15000 | 95 m | 1360 km/h |

Then the air slows it down over a few seconds: at × 100, the Racer flew 500 m further. Look
where you are going! Link isn't hurt, but grass may catch fire. It needs 5 seconds before the next one.

## Lock-on
Hold ZL (C) to keep the view on an enemy, as with Link's bow. It takes the one closest to the middle of the picture, up to 120 m away
and in sight. The camera stays on it, up and down too, so the laser goes straight at it. The nose follows as well: push forward to charge, lean to
the side to circle around it. In Acro only the camera turns, and flying stays yours.

The lock and the laser go to the weak point when there is one: the eye of Ganon's scourges, of a Guardian or of a Hinox, the eyes of the malice, the glowing
parts of the Divine Beasts and of Dark Beast Ganon. The laser aims a little ahead of what moves.

Let go to look ahead again. Press twice quickly for another enemy. When it dies, the view goes to the next one;
hidden for 1.5 seconds, it is lost. It works in both views and with every drone, armed or not.

## Magnetic beam
Fly above Link, an enemy, a rock, a pot, a crate, a barrel, a weapon or a ball, up to 16 m, and press the right stick (G). A cone of light, blue then green, catches the closest one
and lifts it under the drone, and you carry it wherever you like. Press again to drop it, or ZR (Space) to throw it straight ahead: pots break, enemies
fly away waving their arms and are hurt when they land. With the drone's camera, tilt it down to see. From behind,
the view moves back to show what hangs below. Link isn't hurt by the fall.
What can't be lifted is pulled: hold a crank and fly around it to turn it, hold an iron door from the front, up to 3.5 m, and back away or turn with it.
The beam lets go if you go too far. It works with every drone. To turn it off: Options > More settings > Magnetic beam.
The balls are those of the shrines, orbs, iron, stone and spiked ones up to 5 m wide, and the big round rocks near the camps: drop one on the enemies below.
Weapons, bows and shields can be on the ground or against a wall, but not in someone's hands: the beam then takes the enemy. Press A to keep the one you carry.
A torch or another wooden weapon carried by the beam catches fire like in Link's hands: red from a fire, blue from a blue flame, and it lights the lanterns and the furnaces it touches.
The beam doesn't go through roofs.
With "Interactions", it also pulls out the rocks half buried in the ground. If a Korok was hiding under one, it comes out and gives its seed. Others wait for the missing stone of a circle: bring it above the gap. For the one at the top of a spire, come close to the sparkles and stay there: "Examine" shows up once Link has climbed to the top.

## Play with the drone
Options > "Interactions" > "With the drone": Link isn't seen any more, the drone plays his part, in flight, on foot and in the scenes. It doesn't lose hearts, even on the ground (only the Master Sword still takes them when it is drawn), and
it takes off by itself when a save is loaded, after a scene or a ride. In flight, come within
about 12 m of a chest or a Sheikah terminal, or 8 m of an item or a character, with it in view and no wall in between. When "Take", "Open", "Talk" or "Examine" appears, press A (E):

- **Chests**: the beam bends to the lid, opens it, and brings out what is inside.
- **Items and weapons**: the beam picks them up and brings them to the drone.
- **Towers and shrines**: the beam takes the Sheikah Slate out and lays it on the pedestal. Fly into the shrine, and the drone comes out inside. At the end,
  use the monk's shield like a chest: up to 12 m away, from any side.
- **Everything else you would use with A**: signs, books, doors, beds, camp fires, goddess statues, shops, fish, beehives... The drone has a gesture for each:
  the beam turns the handle of a door, reads signs and books line after line, holds the consoles and the display stands. The drone nods to people, bows to
  the statues, settles on a bed.
- **Without any button**: fly into a crate, a barrel, a big rock or a crank to push it, dive on a stake to drive it into the ground, blow on a pinwheel with
  the propellers, from less than 3 m. Fire arrows light the torches, shock arrows and any laser shot the switches made for them.
- **Gyroscope terminals**: the beam starts them, but tilting works as the game wants it, only with the emulated Wii U GamePad, not with a Pro Controller.
- **Horses**: the drone gets on, and rides like Link. F7 gets off and takes off again.
- **Bosses**: they see the drone and fight it, even when "Enemies" is on "Ignore it". Some need more than the laser, as in the game: an iron pillar held with
  Magnesis, a bomb, a Stasis... The last fight starts on a horse: press F7 to take off. Lock on the beast, and an armed drone shoots light arrows at the
  glowing spots, whatever its ammunition.
- During dialogues and scenes, the pad and the camera go back to the game. The flight goes on afterwards, even when the scene took you elsewhere.
- **Cook**: open the map (B), then the inventory (+), and hold up to five ingredients as Link would. Back in flight, they turn in the beam under the drone.
  Come close to a lit cooking pot: when "Cook" appears, press A, and the drone cooks them and brings out the dish. Anywhere else, A drops them and B puts them away.
- **Lift** (a bomb, a rock, a pot...): A turns the magnetic beam on.
- The game saves during the flight.

**To stay on the ground**, land with F7. The game is played as usual, with the drone in the place of Link, until the next loading or scene: the beam holds the weapons, the bow, the slate, or the rock he
would carry over his head. Do there what needs his hands: inventory, map, climbing, fighting. F7, and the flight goes on.
The drone also takes his place in the picture of the inventory: what you choose to hold comes up in its beam.
To play as Link between two flights, press F8: he is seen again, he can be hurt, and the drone waits for F7. During the flight he stays there, seen, with his goggles and his radio. He only leaves, hidden, when the drone needs him to use something, holds his food, or gets
more than 60 m away. Then he goes back to his place. Press F8 again to go back to the drone. It is also in Options > More settings > "Play as".

In flight, every drone also has Magnesis, Stasis, Cryonis and the bombs, see "Sheikah powers". After landing, the game's own runes work too, camera included.

**In the Divine Beasts**, shoot the eyes of the malice, and press A at the terminals: the beam lays the slate on them. To tilt or turn the Beast, land with F7 and use the map, as usual.

What was tried this way: the beginning of the game, parts of several shrines, the whole of Vah Rudania, and the bosses of Hyrule Castle up to the last fight, which wasn't played to its end. Not the other three Divine
Beasts nor the rest of the story: keep another save.

## Ramming enemies
Fly into an enemy at more than 22 km/h to hurt it and push it back. The blow grows with the weight of the drone and
the square of its speed: with the freestyle drone, a red Bokoblin takes four hits at 50 km/h, but only one at
100 km/h. A tiny whoop only annoys them. It can be turned off in the options.

## Flight display
- Top: the drone, its flight mode, the collisions and the view
- Top right: weather, wind speed and where the wind comes from, seen from the drone
- Right: height above the ground, climbing or going down
- Bottom left: speed and motor power, then the Sheikah powers (the chosen one, ready, at work or recharging, then all of them) and the laser of an armed drone
- Bottom, when needed: loss of control after a crash or a hit, range limit

It can be hidden in the options. "Stick display" adds the position of both sticks on the left, alone or with what each
button does: they light up when pressed. It also works with the rest hidden. During a flight, the game's minimap is centred on the drone, and its prompts
(Take, Climb, Talk...) don't appear, unless "Interactions" is on.

## Enemies
"Enemies" in the options:
- **Ignore it** (default): nobody notices the drone or hidden Link.
- **Curious**: they hear the drone and watch it, without attacking.
- **Attack it**: they chase the drone, strike at it and shoot at it. Link can't be hurt during the flight.

Link stays at his place, visible, until the drone is 60 m away or an enemy goes after it: then he follows it, hidden. During the whole flight, neither fire nor lightning touches him or what he carries: wood doesn't burn in the
heat of Death Mountain, metal doesn't attract lightning. It is over 1 to 3 seconds after the landing.
Enemies lying in ambush only react when something comes very close, in "Attack it".

## Saves
The game doesn't save during a flight, unless "Interactions" is on, and only the map can be opened. "Save" is greyed out in the System menu: land to use it. An automatic save due meanwhile
is made after landing, once Link is back where he was.

## Memory and blood moons
When the game runs out of memory, which a fast drone can cause, it plays a blood moon at any hour to hide that it loads everything again. During a flight with
the mod, neither happens: no red sky, no scene, no loading. The mod asks the game to drop the files it no longer uses, and the flight goes on. Until there is
room again, some objects may appear late. The real blood moons, at midnight, stay.

If the mod says that the game is short of memory, give it more: in Cemu, Options > Graphic packs, tick "Extended Memory" (Breath of the Wild > Mods), then
restart the game. This pack comes with Cemu's community graphic packs. It gives the game's files almost three times the room, and uses more of the PC's memory.

## Weather
Wind comes from the game (region and direction) and gets stronger and more turbulent in bad weather. It
is weaker near the ground and behind walls, stops inside houses and caves, and carries the drone away: lean into it to stay in place.
Rain takes some lift away. "Weather effect on the drone" goes from none to 200 %. The weather can also be
chosen, for the whole game; places where the game forces the weather may keep theirs. "Locked" keeps the weather of the moment.

"Time of day" does the same: lock the hour it is, or choose another one, and time stands still for the whole game, in flight or not, except during
the scenes of the story. The hour is part of your saves. With "As in the game", time passes again from there.

Hot air above a fire lifts the drone: light the grass with fire arrows and ride it. So do Revali's Gale (take off or fly into it within
about ten seconds of Link's jump) and the rising currents of the game. This works even with the weather effect at "none".

## Build
Install Visual Studio with "Desktop development with C++" and run `build.bat`. The result is in `dist`.

## License
MIT, see [LICENSE](LICENSE). Uses code from BetterVR. libfpv's server, with Betaflight and SimITL, is a separate
program under GPL-3.0. The 3D drones are under CC BY 4.0, by
raphael.harris.gaffga, INGSOC1984, BlueMesh, PinaPipe and llirikslon. See [THIRD_PARTY.md](THIRD_PARTY.md).
