# BOTW-FPV-Drone-Mod
A mod about controlling a fpv drone in The Legend of Zelda : Breath of the Wild

**Early prototype.** Six drones with their own flight model: thrust, inertia, drag, bounces. They collide
with the world and are pushed around by the weather and explosions. The libfpv/Betaflight model comes next.

## Requirements
- Cemu 2.6 (Windows) using Vulkan
- Your own copy of Breath of the Wild, updated to v208. No game file is included here.
- Recommended: the FPS++ graphic pack, downloaded from Cemu

## Install
1. Extract `BOTW-FPV.bat` and the `BotwFpv` folder next to `Cemu.exe`.
2. Close Cemu, then start it with `BOTW-FPV.bat`, every time. Started with `Cemu.exe`, it runs without the mod.
3. Load your game and press F7.

Cemu itself isn't modified. To remove the mod, delete the two things you extracted and
`graphicPacks/BotwFpv` in the Cemu data folder (usually `%APPDATA%\Cemu`).

### It doesn't work?
- **F7 does nothing**: Cemu was started without `BOTW-FPV.bat`, or it was already open. The "FPV Drone" graphic
  pack (in "Mods") must also be enabled.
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
| D-pad up / down | Page up / down | Camera tilt |
| | F8 | Link follows the drone (default) / stays where he is, range 500 to 1000 m |

### FPV radio
Plug the radio in by USB and choose "joystick" if it asks. No setting is needed in Cemu for the radio, but keep
a pad set there. Move its sticks and it takes over from the pad; unplugged in flight, the drone hovers.

- **DJI FPV Remote Controller 3**, and radios with EdgeTX or OpenTX (RadioMaster, Jumper, FrSky...) set to the
  usual channel order (AETR): ready at once.
- **Any other one** seen by Windows as a joystick: Options > More settings > FPV radio, then move what it asks for.

The same setup chooses the switches to launch and land, change the flight mode, recover and change the view.
"Throttle: Real" is for sticks that stay where you leave them: down = motors idle, up = full power.

## Options
The first page has what changes often: drone, view, flight mode, collisions, weather and enemies. "More
settings" has the rest: flight speed, camera tilt, maximum tilt or rotation speed, weather effect, flight
display, Link, throttle, FPV radio, stick calibration. The bottom of the menu explains the selected line.

If the drone doesn't lean as far in every direction, use "Calibrate the sticks" (for the pad only).
Settings are kept in `BotwFpv/layer/BotwFpv.ini`.

"Flight speed" goes from 50 to 200 %. The drone hovers the same way at every speed.

## Drones
Size, weight and top speed are those of real drones of each kind. In still air, at 100 % flight speed:

| Drone | Weight | Top speed | In flight |
|---|---|---|---|
| Tiny whoop 65 mm | 25 g | 55 km/h | Fits anywhere, but the slightest wind carries it away |
| Cinewhoop 3" | 350 g | 98 km/h | Ducted propellers, smooth and slow to turn |
| Freestyle 5" (default) | 650 g | 148 km/h | Powerful and agile, the all-rounder |
| Racer 5" | 550 g | 193 km/h | The fastest and the sharpest |
| Long range 7" | 950 g | 129 km/h | Heavy and steady, slow to stop |
| Camera drone | 900 g | 76 km/h | Holds its place by itself, even in wind. No Acro mode |

## View from behind
Y (V) shows the drone from behind, and the camera stays out of walls. The drone is drawn over the game's
picture: grass or a tree between it and the camera doesn't hide it.

## Collisions
- **Simple** (default): the drone bounces and flies on. Blows and arrows don't move it.
- **Realistic**: a crash makes the drone tumble, lose power and fall. The harder the crash, the longer it takes
  to get control back. Weapons, arrows, thrown rocks and charging enemies send it flying, and so do
  explosions up to 12 m away. The lighter the drone, the further it goes.

The drone never breaks. X (R) levels it at once.

## Flight display
- Top: the drone, its flight mode, the collisions and the view
- Top right: weather, wind speed and where the wind comes from, seen from the drone
- Right: height above the ground, climbing or going down
- Bottom left: speed and motor power
- Bottom, when needed: loss of control after a crash or a hit, range limit

It can be hidden in the options.

## Enemies
"Enemies" in the options:
- **Ignore it** (default): nobody notices the drone or hidden Link.
- **Curious**: they hear the drone and watch it, without attacking.
- **Attack it**: they chase the drone, strike at it and shoot at it. Link can't be hurt during the flight.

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
MIT, see [LICENSE](LICENSE). Uses code from BetterVR. The 3D drones are under CC BY 4.0, by
raphael.harris.gaffga, INGSOC1984, BlueMesh, PinaPipe and llirikslon. See [THIRD_PARTY.md](THIRD_PARTY.md).
