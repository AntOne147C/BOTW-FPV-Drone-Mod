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

| Pad | Keyboard | Action |
|---|---|---|
| | F7 | Launch the drone / stop: Link is back where he was |
| + (in flight) | F6 | Options |
| - | F7 | Stop |
| Left stick | Z S Q D (W S A D) | Throttle and yaw. Centre = hover |
| Right stick | Arrows | Pitch and roll |
| A | , (M) | Angle (levels itself) / Acro (real freestyle) |
| X | R | Recover after a crash |
| Y | V | View from the drone / from behind |
| L | 1 | Drop the round Sheikah bomb, then detonate it |
| R | 2 | Drop the cube Sheikah bomb, then detonate it |
| ZR | Space | Laser, with the Sheikah Guardian drone. Hold to keep firing |
| D-pad up / down | Page up / down | Camera tilt, from 50° up to 90° down |
| D-pad right (in flight) | F9 (any time) | Start / stop recording a video |
| | F8 | Link follows the drone (default) / stays where he is, range 500 to 1000 m |

### FPV radio
Plug the radio in by USB and choose "joystick" if it asks. No setting is needed in Cemu for the radio, but keep
a pad set there. Move its sticks and it takes over from the pad; unplugged in flight, the drone hovers.

- **DJI FPV Remote Controller 3**, and radios with EdgeTX or OpenTX (RadioMaster, Jumper, FrSky...) set to the
  usual channel order (AETR): ready at once.
- **DJI RC 3**: ARM (start/stop) launches and lands, like F7. The left switch tilts the camera: hold it up or down.
  C1 is the round bomb, the back button at the bottom right the cube, and the top left button recovers after a crash.
  Buttons may sit elsewhere on your radio: `BotwFpv.log` has the number of each one you press.
- For real flying, set "Throttle" to "Real" in the options.
- **Any other one** seen by Windows as a joystick: Options > More settings > FPV radio, then move what it asks for.

That setup (Options > More settings > FPV radio) also chooses the switches to launch and land, change the flight mode, recover, change the view, drop each bomb, shoot the laser,
tilt the camera both ways and record a video.
"Throttle: Real" is for sticks that stay where you leave them: down = motors idle, up = full power.

## Options
The first page has what changes often: drone, view, flight mode, collisions, weather and enemies. "More
settings" has the rest: flight model, flight speed, camera tilt, maximum tilt or rotation speed, ramming, weather effect, flight
display, drone sounds, Link, throttle, FPV radio, stick calibration. The bottom of the menu explains the selected line.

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
| Sheikah Guardian | 600 g | 198 km/h | Ancient technology: fast, agile, steady in the wind, and armed with a laser |

## View from behind
Y (V) shows the drone from behind, a little larger than life to see it well, and the camera stays out of walls. Grass, trees and rocks in front
of the drone hide it.

## Sounds
Motors, wind, crashes, bombs and beeps, all made by the mod. Only the laser sounds like the Guardians: the mod reads those
sounds from your own copy of the game while it runs, none is included. They follow the size of the drone and its power, and get
softer from behind. "Drone sounds" in the options sets their volume, or turns them off.

## Videos
F9, or the D-pad to the right in flight, starts and stops a video. It is saved in the `BOTW FPV` folder of your Videos,
as an MP4 file at up to 1080p and 60 pictures per second, with the sound of the game and of the drone. The flight display is
in it unless you hide it in the options; the red "REC" isn't. Count about 100 to 180 MB per minute.
Windows N needs the Media Feature Pack, and the sound needs Windows 10 version 2004 or later.

## Collisions
- **Simple** (default): the drone bounces and flies on. Blows and arrows don't move it.
- **Realistic**: a crash makes the drone tumble, lose power and fall. The harder the crash, the longer it takes
  to get control back. Weapons, arrows, thrown rocks and charging enemies send it flying, and so do
  explosions up to 12 m away. The lighter the drone, the further it goes.

The drone never breaks. X (R) levels it at once.

## Sheikah bombs
The drone carries both remote bombs, round and cube, even before Link has their runes. The first press drops the
bomb, which keeps the speed of the drone; the second one detonates it, from any distance. They are the game's own
bombs, with its damage and recharge time. The drone goes through the bombs it dropped, so you can
let go of one in a dive, but not through their blast: with realistic collisions, stay more than 12 m away.
After landing, a bomb left far from Link vanishes. The cube is slowed down by the air more than the round one, as in the game.

## Laser
The Sheikah Guardian drone shoots the beam of the game's Guardians from its nose. Press ZR (Space): it charges for 0.7 s
while a red line shows the aim, then shoots and cools down for 0.9 s. It goes where the drone looks: the sight on the
screen shows the point and its distance, up to 300 m, from behind too. Tilt the camera (D-pad up / down) to aim lower or higher.
It is as strong as a Guardian's and explodes on what it hits: stay away from the blast. It never hits Link.
On an FPV radio, choose a switch for it in Options > More settings > FPV radio. Without one, the button of the round bomb
shoots the laser with this drone (C1 on the DJI RC 3).

## Ramming enemies
Fly into an enemy at more than 22 km/h to hurt it and push it back. The blow grows with the weight of the drone and
the square of its speed: with the freestyle drone, a red Bokoblin takes four hits at 50 km/h, but only one at
100 km/h. A tiny whoop only annoys them. It can be turned off in the options.

## Flight display
- Top: the drone, its flight mode, the collisions and the view
- Top right: weather, wind speed and where the wind comes from, seen from the drone
- Right: height above the ground, climbing or going down
- Bottom left: speed and motor power, then the two bombs: ready, dropped or recharging, and the laser of the Sheikah drone
- Bottom, when needed: loss of control after a crash or a hit, range limit

It can be hidden in the options. During a flight, the game's minimap is centred on the drone, and its prompts
(Take, Climb, Talk...) don't appear.

## Enemies
"Enemies" in the options:
- **Ignore it** (default): nobody notices the drone or hidden Link.
- **Curious**: they hear the drone and watch it, without attacking.
- **Attack it**: they chase the drone, strike at it and shoot at it. Link can't be hurt during the flight.

Link stays at his place, visible, until the drone is 60 m away or an enemy goes after it: then he follows it, hidden.
Enemies lying in ambush only react when something comes very close, in "Attack it".

## Saves
The game doesn't save during a flight and its own menus can't be opened. An automatic save due meanwhile
is made after landing, once Link is back where he was.

## Weather
Wind comes from the game (region and direction) and gets stronger and more turbulent in bad weather. It
is weaker near the ground and behind walls, and carries the drone away: lean into it to stay in place.
Rain takes some lift away. "Weather effect on the drone" goes from none to 200 %. The weather can also be
chosen, for the whole game; places where the game forces the weather may keep theirs.

## Build
Install Visual Studio with "Desktop development with C++" and run `build.bat`. The result is in `dist`.

## License
MIT, see [LICENSE](LICENSE). Uses code from BetterVR. libfpv's server, with Betaflight and SimITL, is a separate
program under GPL-3.0. The 3D drones are under CC BY 4.0, by
raphael.harris.gaffga, INGSOC1984, BlueMesh, PinaPipe and llirikslon. See [THIRD_PARTY.md](THIRD_PARTY.md).
