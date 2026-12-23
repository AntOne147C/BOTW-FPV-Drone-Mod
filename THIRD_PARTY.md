# Third-party code and 3D models

## 3D models of the drones

`resources/models/*.mesh`, also inside `BotwFpv.dll`, are **not** under the MIT license of this project but under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), like the models they were made from:

| Drone | Model | Author |
| --- | --- | --- |
| Cinewhoop | [DJI Avata2](https://sketchfab.com/3d-models/dji-avata2-e27ed758e2174a89a48368e84027f8d9) | [raphael.harris.gaffga](https://sketchfab.com/raphael.harris.gaffga) |
| Freestyle | [ESP32-S3 3.5" FPV Quadcopter (Blender)](https://sketchfab.com/3d-models/esp32-s3-35-fpv-quadcopter-blender-0c1b62afd65a48caa55ac5fee5b18a7b) | [INGSOC1984](https://sketchfab.com/INGSOC1984) |
| Racer | [Racing drone (Lite Graphics Version)](https://sketchfab.com/3d-models/racing-drone-lite-graphics-version-370fa7dd443c409789c9b0a2794a61ac) | [BlueMesh](https://sketchfab.com/VapTor) |
| Long range | [FPV Drone](https://sketchfab.com/3d-models/fpv-drone-92152c31ec9a4a87b2a0478bd114d293) | [PinaPipe](https://sketchfab.com/PinaPipe) |
| Camera drone | [DJI Mavic 3](https://sketchfab.com/3d-models/dji-mavic-3-c5a5abae1dea468ab73b1bdc7d616fa6) | [llirikslon](https://sketchfab.com/llirikslon) |

Changes: hidden parts removed, simplified, textures turned into plain colors, some brightened, resized; the racer
got other propellers. Made with `tools/import-models.ps1`. The authors do not endorse this mod.
DJI, Avata and Mavic are trademarks of DJI, which has nothing to do with this mod.

## libfpv, Betaflight and SimITL

`third_party/libfpv`, `BotwFpv/layer/libfpv` in the releases, comes unchanged from
[libfpv 1.10.0](https://github.com/hammerill/libfpv/releases/tag/v1.10.0), except for one added file:

- `libfpv.dll` and `libfpv.h`, the part the mod loads: MIT, Copyright (c) 2026 libfpv contributors (`LICENSE-MIT`).
- `libfpv-server.exe`, a separate program with [Betaflight](https://github.com/betaflight/betaflight) and
  [SimITL](https://github.com/AJ92/SimITL), and `libfpv-presets/`: **GPL-3.0** (`LICENSE`). Their complete source code
  is `libfpv-1.10.0-source.tar.gz`, on the release page above.
- `libfpv-presets/quad/botwfpv-cinewhoop-3.json` was made for this mod from `vtx-slayer-one-3.json`: GPL-3.0 too.

Their authors do not endorse this mod.

## BetterVR

Hook addresses, the Cemu CPU state layout and several routines of
`resources/graphicPack/patch_BotwFpv.asm` come from
[BetterVR](https://github.com/Crementif/BotW-BetterVR) 0.9.23.

> MIT License
>
> Copyright (c) 2021 Crementif
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to deal
> in the Software without restriction, including without limitation the rights
> to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
> copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all
> copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

## Vulkan-Headers

Downloaded at build time from [KhronosGroup/Vulkan-Headers](https://github.com/KhronosGroup/Vulkan-Headers),
Apache-2.0 OR MIT.
