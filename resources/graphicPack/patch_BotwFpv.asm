[BotwFpv_V208]
moduleMatches = 0x6267BFD0

; Game side of the mod, for BOTW v208 only. The hook_Fpv* functions are in src/hooks.cpp.
; Hook sites and several routines come from BetterVR (MIT, (c) 2021 Crementif), see THIRD_PARTY.md.

.origin = codecave

; Set to 1 by the DLL. While it is 0 (Cemu started without the mod) the camera stays untouched.
fpvActive:
.int 0
; Set to 1 while Link follows the drone, 2 when only his life is kept. Must stay right after fpvActive.
fpvProtectLink:
.int 0
; Set to 1 during a flight. Must stay right after fpvProtectLink.
fpvBlockEvents:
.int 0
; 0 = as the game says, 1 = cold, 2 = not cold. Must stay right after fpvBlockEvents.
fpvCold:
.int 0
; Link while others should aim at the drone, else 0. Then what they are told: transform, point aimed at
; and speed. Must stay right after fpvCold.
fpvAimActor:
.int 0
fpvAimMtx:
.float 0,0,0,0
.float 0,0,0,0
.float 0,0,0,0
fpvAimPoint:
.float 0,0,0
fpvAimVel:
.float 0,0,0
; Where the game's maps believe Link is, and which way he looks. Must stay right after fpvAimVel.
fpvMapPoint:
.float 0,0,0
fpvMapAhead:
.float 0,0,0
; 1 = the drone does what Link would: the game offers its actions, plays its scenes and saves. Must stay right after.
fpvInteract:
.int 0
; The chest or the terminal the drone may use from where it is, else 0. Must stay right after.
fpvInReach:
.int 0
; The boomerangs around the drone, 0 = no more: nobody can take them. Must stay right after.
fpvCircling:
.int 0,0,0,0
.int 0,0,0,0


; ==================================================================================
; Every physics step of a character: move the drone, casting the rays the DLL asks for.
; r31 = character controller

FPV_CAST_RAY = 0x4650
FPV_MOVE_LINK = 0x4651
FPV_PUSH = 0x4652

FpvScratch = 0x20
FpvRayFrom = FpvScratch + 0x00
FpvRayDelta = FpvScratch + 0x0C
FpvRayHit = FpvScratch + 0x18
FpvRayGroundHit = FpvScratch + 0x24
FpvRayExtraLayers = FpvScratch + 0x28
FpvRayLayers = FpvScratch + 0x30
FpvOrder = FpvScratch + 0x60
FpvMover = FpvScratch + 0x5C    ; character controller of who is moved, and for the DLL, who it is
FpvMoved = FpvScratch + 0x64
FpvQuery = 0x88

fpvPhysicsStep:
stwu r1, -0x180(r1)
mflr r0
stw r0, 0x184(r1)
stw r30, 0x14(r1)
stw r31, 0x18(r1)

mr r3, r31
addi r4, r1, FpvScratch
lis r5, fpvActive@ha
addi r5, r5, fpvActive@l
bla import.coreinit.hook_FpvTick

fpvPhysicsStep_Loop:
lwz r31, 0x18(r1)
cmpwi r3, FPV_MOVE_LINK
beq fpvPhysicsStep_MoveLink
cmpwi r3, FPV_PUSH
beq fpvPhysicsStep_MoveLink
cmpwi r3, FPV_CAST_RAY
bne fpvPhysicsStep_Done

addi r3, r1, FpvQuery
li r4, 0
addi r5, r1, FpvRayGroundHit
bl RayCastBodyQuery_ctor

; collide with what Link collides with, plus what the DLL adds. setLayers reads words 0 and 2.
lwz r0, 0x208(r31)
lwz r11, FpvRayExtraLayers(r1)
or r0, r0, r11
stw r0, FpvRayLayers(r1)
lwz r0, 0x210(r31)
stw r0, FpvRayLayers + 0x08(r1)
addi r3, r1, FpvQuery
addi r4, r1, FpvRayLayers
bl RayCast_setLayers

addi r3, r1, FpvQuery
addi r4, r1, FpvRayFrom
addi r5, r1, FpvRayDelta
bl RayCast_setFromAndDelta

addi r3, r1, FpvQuery
li r4, 0
bl RayCastBodyQuery_worldRayCast
mr r30, r3
cmpwi r30, 0
beq fpvPhysicsStep_NoHit

addi r3, r1, FpvQuery
addi r4, r1, FpvRayHit
bl RayCast_getHitPosition

fpvPhysicsStep_NoHit:
addi r3, r1, FpvQuery
li r4, 2
bl RayCastBodyQuery_dtor

addi r3, r1, FpvScratch
mr r4, r30
bla import.coreinit.hook_FpvRayResult
b fpvPhysicsStep_Loop

; put this character somewhere else, the way BetterVR does it, or give it a speed
fpvPhysicsStep_MoveLink:
stw r3, FpvOrder(r1)
lwz r31, FpvMover(r1)
lwz r11, 0xE8(r31)
extrwi. r0, r11, 1, 15
li r30, 0
beq fpvPhysicsStep_MainBody
lwz r30, 0x230(r31) ; other body in use (ragdoll...)
fpvPhysicsStep_MainBody:
cmpwi r30, 0
bne fpvPhysicsStep_HaveBody
lwz r30, 0x4(r31)
fpvPhysicsStep_HaveBody:
lwz r0, FpvOrder(r1)
cmpwi r0, FPV_PUSH
bne fpvPhysicsStep_Move
mr r3, r30
addi r4, r1, FpvScratch
lis r12, RigidBody_setLinearVelocity@ha
addi r12, r12, RigidBody_setLinearVelocity@l
mtctr r12
bctrl
b fpvPhysicsStep_Done
fpvPhysicsStep_Move:
mr r3, r30
addi r4, r1, FpvScratch
bl RigidBody_getTransform
addi r3, r1, FpvScratch
bla import.coreinit.hook_FpvLinkTransform
mr r3, r30
addi r4, r1, FpvScratch
li r5, 1
bl RigidBody_setTransform
lwz r0, 0x4(r31)
cmpw r0, r30
bne fpvPhysicsStep_Done
mr r3, r31
bl CharacterController_syncPosition

fpvPhysicsStep_Done:
lwz r31, 0x18(r1)
lwz r30, 0x14(r1)
lwz r0, 0x184(r1)
mtlr r0
addi r1, r1, 0x180
lwz r3, 0x4(r31) ; replaced instruction
blr

0x0344DCF8 = bla fpvPhysicsStep

0x03488A30 = RigidBody_getTransform:
0x03486CD4 = RigidBody_setTransform:
0x0344B864 = CharacterController_syncPosition:
0x034C9C70 = RayCast_setLayers:
0x034C9E1C = RayCast_setFromAndDelta:
0x034C9F68 = RayCast_getHitPosition:
0x034CC1F8 = RayCastBodyQuery_ctor:
0x034CC2CC = RayCastBodyQuery_worldRayCast:
0x034CC278 = RayCastBodyQuery_dtor:


; ==================================================================================
; The game just read a pad with KPADReadEx (r30 = its samples): the DLL takes the sticks in flight.

fpvPad:
stw r3, 0xF00(r30) ; replaced instruction
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bnelr
lis r12, import.coreinit.hook_FpvPad@ha
addi r12, r12, import.coreinit.hook_FpvPad@l
mtctr r12
bctr

0x030DA1C4 = bla fpvPad


; ==================================================================================
; The game just chose the weather, right before it compares it with the current one.
; r26 = its choice, r30 = weather manager

fpvWeather:
lbz r0, 0x18(r30) ; replaced instruction
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bnelr
lis r12, import.coreinit.hook_FpvWeather@ha
addi r12, r12, import.coreinit.hook_FpvWeather@l
mtctr r12
bctr

0x03668FC4 = bla fpvWeather

; "Is it cold enough for snow here?" The game turns snow into rain, and the reverse, with this.
fpvIsCold:
lis r12, fpvCold@ha
lwz r12, fpvCold@l(r12)
cmpwi r12, 1
beq fpvIsCold_Yes
cmpwi r12, 2
beq fpvIsCold_No
mflr r0 ; replaced instruction
lis r12, WeatherMgr_isCold_Continue@ha
addi r12, r12, WeatherMgr_isCold_Continue@l
mtctr r12
bctr
fpvIsCold_Yes:
li r3, 1
blr
fpvIsCold_No:
li r3, 0
blr

0x03666048 = ba fpvIsCold
0x0366604C = WeatherMgr_isCold_Continue:

; Temperature given to the game's effects and sounds, which picks rain or snowflakes. Link doesn't feel it.
fpvColdAir:
.float -10
fpvWarmAir:
.float 10

fpvEffectTemperature:
lfs f1, 0x2C(r7) ; replaced instruction
lis r12, fpvCold@ha
lwz r12, fpvCold@l(r12)
cmpwi r12, 0
beqlr
cmpwi r12, 1
lis r12, fpvWarmAir@ha
lfs f1, fpvWarmAir@l(r12)
bnelr
lis r12, fpvColdAir@ha
lfs f1, fpvColdAir@l(r12)
blr

0x0383BED4 = bla fpvEffectTemperature


; ==================================================================================
; Awareness: what enemies, animals and people notice while the drone flies.

fpvSenseRoom: ; position, then transform
.float 0,0,0
.float 0,0,0,0
.float 0,0,0,0
.float 0,0,0,0

; r3 = who, r4 = sense, r5 = position, r6 = what, r7 = its transform
fpvSense:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvSense_Original
mflr r0
stwu r1, -0x10(r1)
stw r0, 0x14(r1)
lis r11, fpvSenseRoom@ha
addi r11, r11, fpvSenseRoom@l
bla import.coreinit.hook_FpvSense
lwz r0, 0x14(r1)
mtlr r0
addi r1, r1, 0x10
cmpwi r12, 1
beqlr
fpvSense_Original:
stwu r1, -0x28(r1) ; replaced instruction
lis r12, Awareness_sense_Continue@ha
addi r12, r12, Awareness_sense_Continue@l
mtctr r12
bctr

0x0317E358 = ba fpvSense
0x0317E35C = Awareness_sense_Continue:

; the point looked at was just computed at r1 + 8, r26 = what
fpvSenseEye:
lwz r12, 0x38(r25) ; replaced instruction
lis r11, fpvBlockEvents@ha
lwz r11, fpvBlockEvents@l(r11)
cmpwi r11, 1
bnelr
lis r11, import.coreinit.hook_FpvSenseEye@ha
addi r11, r11, import.coreinit.hook_FpvSenseEye@l
mtctr r11
bctr

0x03181588 = bla fpvSenseEye


; ==================================================================================
; What aims at Link aims at the drone. Actors ask where others are through these getters: for Link
; (fpvAimActor) they answer with the drone. r31 = the actor asked about, r0 must be kept.

fpvAimMatrix: ; getMtx
addi r3, r31, 0x1F8 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimMtx@ha
addi r3, r3, fpvAimMtx@l
blr

0x030E3B3C = bla fpvAimMatrix

fpvAimAttention: ; getAttentionPos
addi r3, r31, 0x28C ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E3C14 = bla fpvAimAttention

fpvAimLookAt: ; getLookAtPos
addi r3, r31, 0x298 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E3CF0 = bla fpvAimLookAt

fpvAimCursor: ; getCursorBasePos
addi r3, r31, 0x2A4 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E3DC8 = bla fpvAimCursor

fpvAimObstacle: ; getAtObstacleChkPos
addi r3, r31, 0x2E0 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E3EA0 = bla fpvAimObstacle

fpvAimCut: ; getCutTargetPos
addi r3, r31, 0x2B0 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E4050 = bla fpvAimCut

fpvAimDrive: ; getAttackDrivePos
addi r3, r31, 0x2D4 ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimPoint@ha
addi r3, r3, fpvAimPoint@l
blr

0x030E42FC = bla fpvAimDrive

fpvAimSpeed: ; getVel
addi r3, r31, 0x25C ; replaced instruction
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bnelr
lis r3, fpvAimVel@ha
addi r3, r3, fpvAimVel@l
blr

0x030E43D4 = bla fpvAimSpeed

fpvAimBow: ; getLockOnBowPos, read from r31 + 0x2C8
lis r12, fpvAimActor@ha
lwz r12, fpvAimActor@l(r12)
cmpw r12, r31
bne fpvAimBow_Read
lis r31, fpvAimPoint@ha ; restored by the function itself
addi r31, r31, fpvAimPoint@l
subi r31, r31, 0x2C8
fpvAimBow_Read:
lfs f0, 0x2C8(r31) ; replaced instruction
blr

0x030E4208 = bla fpvAimBow


; ==================================================================================
; No save during a flight: it would keep Link where he follows the drone. "Is saving refused now?",
; asked before every save. An automatic save waits for the end of the flight.
fpvSaveRefused:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvSaveRefused_Original
lis r12, fpvInteract@ha
lwz r12, fpvInteract@l(r12)
cmpwi r12, 1
beq fpvSaveRefused_Original
li r3, 1
blr
fpvSaveRefused_Original:
mflr r0 ; replaced instruction
lis r12, SaveMgr_isRefused_Continue@ha
addi r12, r12, SaveMgr_isRefused_Continue@l
mtctr r12
bctr

0x02E3BF20 = ba fpvSaveRefused
0x02E3BF24 = SaveMgr_isRefused_Continue:


; The System page of the menu gets its buttons ready. In flight, "Save" is greyed out by the game itself, as in the
; trials where it can't be used: land first. r3 = the page
fpvSystemPage:
mflr r0
stwu r1, -0x18(r1)
stw r0, 0x1C(r1)
stw r30, 0x10(r1)
mr r30, r3
li r4, 0 ; the page remembers it from the last time. The game locks it again when it wants to
bl fpvSystemPage_LockSave
mr r3, r30
bl fpvSystemPage_Original
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvSystemPage_Done
li r4, 1
bl fpvSystemPage_LockSave
fpvSystemPage_Done:
lwz r30, 0x10(r1)
lwz r0, 0x1C(r1)
mtlr r0
addi r1, r1, 0x18
blr
fpvSystemPage_LockSave: ; r4 = 1 to lock, 0 to unlock
lwz r3, 0xA4(r30) ; its Save button
cmpwi r3, 0
beqlr
lwz r12, 0x10(r3)
lwz r12, 0x12C(r12)
mtctr r12
bctr
fpvSystemPage_Original:
mflr r0 ; replaced instruction
lis r12, SystemPage_prepare_Continue@ha
addi r12, r12, SystemPage_prepare_Continue@l
mtctr r12
bctr

0x02F16FB8 = ba fpvSystemPage
0x02F16FBC = SystemPage_prepare_Continue:


; ==================================================================================
; An actor was created: walk the actor list to find Link. From BetterVR.

fpvActorCreated:
stw r7, 0x20(r28) ; replaced instruction

mflr r0
stwu r1, -0x0C(r1)
stw r0, 0x10(r1)
stw r5, 0x08(r1)
stw r6, 0x04(r1)

addi r3, r28, 0x18
lwz r0, 0x24(r28)
li r5, 0
mr r6, r3

fpvActorCreated_Loop:
subf r6, r0, r6
bl import.coreinit.hook_FpvActor
add r6, r6, r0
addi r6, r6, 0x04
lwz r6, 0x00(r6)
addi r5, r5, 1
cmpw r5, r7
blt fpvActorCreated_Loop

lwz r6, 0x04(r1)
lwz r5, 0x08(r1)
lwz r0, 0x10(r1)
mtlr r0
addi r1, r1, 0x0C
mr r3, r31
blr

0x037B7698 = bla fpvActorCreated


; ==================================================================================
; Gameplay camera, used for culling and streaming. From BetterVR.
; r31 = camera actor

fpvGameplayCamera:
lfs f0, 0xEC0(r31)
stfs f0, 0x5CC(r31)
lfs f13, 0xEB8(r31)
stfs f13, 0x5C4(r31)

mflr r0
stwu r1, -0x58(r1)
stw r0, 0x5C(r1)
stw r3, 0x54(r1)

bl import.coreinit.hook_FpvGameplayCamera
cmpwi r3, 1
bne fpvGameplayCamera_Done

; Link does nothing in this scene: what the DLL wants made or removed is done from here.
stwu r1, -0x40(r1)
stw r4, 0x10(r1)
stw r5, 0x14(r1)
stw r6, 0x18(r1)
stw r7, 0x1C(r1)
stw r8, 0x20(r1)
stw r9, 0x24(r1)
stw r10, 0x28(r1)
stw r11, 0x2C(r1)
stw r12, 0x30(r1)
li r3, 0
bl fpvBombs
lwz r4, 0x10(r1)
lwz r5, 0x14(r1)
lwz r6, 0x18(r1)
lwz r7, 0x1C(r1)
lwz r8, 0x20(r1)
lwz r9, 0x24(r1)
lwz r10, 0x28(r1)
lwz r11, 0x2C(r1)
lwz r12, 0x30(r1)
addi r1, r1, 0x40

fpvGameplayCamera_Done:
lwz r3, 0x54(r1)
lwz r0, 0x5C(r1)
mtlr r0
addi r1, r1, 0x58
addi r3, r31, 0xE78
blr

0x02C054FC = bla fpvGameplayCamera
0x02C05590 = bla fpvGameplayCamera


; ==================================================================================
; agl::lyr::Layer::getRenderCamera, the camera really used to draw: this one can roll. From BetterVR.

const_0:
.float 0.0
0x10323118 = const_epsilon:
0x105978C4 = sDefaultCameraMatrix:

fpvRenderCameraCopy:
.float 0,0,0,0
.float 0,0,0,0
.float 0,0,0,0
.int 0x1027B294
.float 0,0,0
.float 0,0,1
.float 0,1,0

fpvGetRenderCamera:
lhz r0, 0x52(r3)
clrlwi. r12, r0, 31
bne fpvTestCameraFlags
extrwi. r11, r0, 1,26
beq fpvReturnLayerCamera

fpvTestCameraFlags:
extrwi. r11, r0, 1,30
beq fpvReturnLayerCamera
lwz r12, 0x19C(r3)
cmpwi r12, 0
bne fpvReturnDefaultCamera

fpvReturnLayerCamera:
lwz r0, 0x48(r3)
mr r11, r3 ; for the DLL
lis r3, sDefaultCameraMatrix@ha
addi r3, r3, sDefaultCameraMatrix@l
cmpwi r0, 0
beqlr
mr r3, r0

; leave it alone when the mod isn't running
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bnelr

; skip cameras that aren't placed in the world
lis r12, const_0@ha
lfs f12, const_0@l(r12)
lfs f13, 0x34(r3)
fcmpu cr0, f12, f13
beqlr

fmr f13, f1
lfs f1, 0x48(r3)
.int 0xFC200A10 ; fabs f1, f1
fmr f12, f1
fmr f1, f13
lis r12, const_epsilon@ha
lfs f13, const_epsilon@l(r12)
fcmpu cr0, f12, f13
bltlr

lis r12, import.coreinit.hook_FpvRenderCamera@ha
addi r12, r12, import.coreinit.hook_FpvRenderCamera@l
mtctr r12
lis r12, fpvRenderCameraCopy@ha
addi r12, r12, fpvRenderCameraCopy@l
bctr

fpvReturnDefaultCamera:
addi r3, r12, 4
blr

0x03AE4AA0 = ba fpvGetRenderCamera


; ==================================================================================
; Link hidden and protected while he follows the drone. Same places as Cemu's "Infinite Hearts" and
; "Infinite Stamina" packs, but only while fpvProtectLink is set.

fpvStoreLife:
lis r12, fpvProtectLink@ha
lwz r12, fpvProtectLink@l(r12)
cmpwi r12, 0
beq fpvStoreLife_Store
lwz r12, 0(r28)
cmpw r31, r12 ; he can still be healed
bltlr
fpvStoreLife_Store:
stw r31, 0(r28) ; replaced instruction
blr

0x02D452A4 = bla fpvStoreLife

fpvUseStamina:
fadds f29, f1, f30 ; replaced instruction
lis r12, fpvProtectLink@ha
lwz r12, fpvProtectLink@l(r12)
cmpwi r12, 1
bnelr
fmr f29, f1
blr

0x02D90CC0 = bla fpvUseStamina

; Actor::setOpacity, complete. r3 = actor, f1 = opacity
fpvSetOpacity:
lis r12, fpvProtectLink@ha
lwz r12, fpvProtectLink@l(r12)
cmpwi r12, 1
bne fpvSetOpacity_Original
lis r12, import.coreinit.hook_FpvSetOpacity@ha
addi r12, r12, import.coreinit.hook_FpvSetOpacity@l
mtctr r12
bctr

fpvSetOpacity_Original:
lfs f0, 0x33C(r3)
fcmpu cr0, f0, f1
beqlr
stfs f1, 0x33C(r3)
li r0, 1
stb r0, 0x436(r3)
blr

0x037B13AC = ba fpvSetOpacity

; Fire and lightning leave Link and what he carries alone. r3 = something that can burn, or attract lightning.
; Answer: cr0 "equal" = to be left alone. r3 to r7 are kept.
fpvShelter:
lis r12, fpvProtectLink@ha
lwz r12, fpvProtectLink@l(r12)
cmpwi r12, 1
bnelr
stwu r1, -0x40(r1)
mflr r0
stw r0, 0x44(r1)
stw r3, 0x10(r1)
stw r4, 0x14(r1)
stw r5, 0x18(r1)
stw r6, 0x1C(r1)
stw r7, 0x20(r1)
bla import.coreinit.hook_FpvShelter
cmpwi r3, 1
lwz r3, 0x10(r1)
lwz r4, 0x14(r1)
lwz r5, 0x18(r1)
lwz r6, 0x1C(r1)
lwz r7, 0x20(r1)
lwz r0, 0x44(r1)
mtlr r0
addi r1, r1, 0x40
blr

; "How hot is the air?" From 1 on, wood catches fire, like on Death Mountain.
fpvHotAir:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
bl fpvShelter
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
bne fpvHotAir_Original
li r3, 0
blr
fpvHotAir_Original:
mflr r0 ; replaced instruction
lis r12, Chemical_hotAir_Continue@ha
addi r12, r12, Chemical_hotAir_Continue@l
mtctr r12
bctr

0x0319893C = ba fpvHotAir
0x03198940 = Chemical_hotAir_Continue:

; A flame, or the hot air, heats something. r3 = the thing
fpvHeat:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
bl fpvShelter
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
beqlr
stwu r1, -0xB0(r1) ; replaced instruction
lis r12, Chemical_heat_Continue@ha
addi r12, r12, Chemical_heat_Continue@l
mtctr r12
bctr

0x03199E28 = ba fpvHeat
0x03199E2C = Chemical_heat_Continue:

; "Can lightning strike this?" r4 = the thing
fpvLightning:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
stw r3, 0x10(r1)
mr r3, r4
bl fpvShelter
lwz r3, 0x10(r1)
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
bne fpvLightning_Original
li r3, 0
blr
fpvLightning_Original:
mflr r0 ; replaced instruction
lis r12, Lightning_canStrike_Continue@ha
addi r12, r12, Lightning_canStrike_Continue@l
mtctr r12
bctr

0x031A53C0 = ba fpvLightning
0x031A53C4 = Lightning_canStrike_Continue:


; ==================================================================================
; No dialogue or cutscene during a flight.

; EventMgr, start of an event, r29 = event description. Refusing goes through the game's own
; "can't start now" exit.
fpvEventGate:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvEventGate_Allow
bla import.coreinit.hook_FpvEventGate
cmpwi r3, 1
bne fpvEventGate_Allow
lis r12, EventMgr_startEvent_Refuse@ha
addi r12, r12, EventMgr_startEvent_Refuse@l
mtctr r12
bctr
fpvEventGate_Allow:
lwz r28, 0x34(r29) ; replaced instruction
lis r12, EventMgr_startEvent_Continue@ha
addi r12, r12, EventMgr_startEvent_Continue@l
mtctr r12
bctr

0x031C80D8 = ba fpvEventGate
0x031C80DC = EventMgr_startEvent_Continue:
0x031C8334 = EventMgr_startEvent_Refuse:

; Flag tested before the game brings Link back to the Great Plateau (event Demo048_0). When it is set
; he is left alone, so pretend it is during a flight.
fpvPlateauFlag:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvPlateauFlag_Original
li r3, 1
blr
fpvPlateauFlag_Original:
mr r4, r3 ; replaced instruction
lis r12, PlateauFlag_Continue@ha
addi r12, r12, PlateauFlag_Continue@l
mtctr r12
bctr

0x02E17764 = ba fpvPlateauFlag
0x02E17768 = PlateauFlag_Continue:

; Before the paraglider, Link must stay in a rectangle around the plateau (x -1600 to -350, z 1400 to 2400).
; Outside, the game stops him for good until it has brought him back, one heart less. Not in flight.
fpvPlateauEdge:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
beq fpvPlateauEdge_Inside
lis r4, 0x101E ; replaced instruction
lis r12, PlateauEdge_Outside@ha
addi r12, r12, PlateauEdge_Outside@l
mtctr r12
bctr
fpvPlateauEdge_Inside:
lis r12, PlateauEdge_Inside@ha
addi r12, r12, PlateauEdge_Inside@l
mtctr r12
bctr

0x02D16F34 = ba fpvPlateauEdge
0x02D16F38 = PlateauEdge_Outside:
0x02D17010 = PlateauEdge_Inside:

; "Has Link fallen out of the world?" (player state PlayerHellStartWait). Outside the Great Plateau the
; game says yes, takes a heart and moves him. It does not test the flag above, so answer no in flight.
fpvVoidFall:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvVoidFall_Original
li r3, 0
blr
fpvVoidFall_Original:
mflr r0 ; replaced instruction
lis r12, VoidFall_Continue@ha
addi r12, r12, VoidFall_Continue@l
mtctr r12
bctr

0x02D0BC94 = ba fpvVoidFall
0x02D0BC98 = VoidFall_Continue:

; The area outside the plateau tells him so with a message (0x03000007), which also locks the game's
; camera until he has been moved. Leave it unread in flight.
fpvVoidMessage:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvVoidMessage_Original
lis r12, VoidMessage_Done@ha
addi r12, r12, VoidMessage_Done@l
mtctr r12
bctr
fpvVoidMessage_Original:
lwz r10, 0(r30) ; replaced instruction
lis r12, VoidMessage_Continue@ha
addi r12, r12, VoidMessage_Continue@l
mtctr r12
bctr

0x02D20840 = ba fpvVoidMessage
0x02D20844 = VoidMessage_Continue:
0x02D2087C = VoidMessage_Done:

; Short of memory, the game turns the moon red at any hour: its scene hides that everything is loaded again. Neither the
; moon nor the loading: the game goes on, and only forgets the files it doesn't use any more (see fpvBombs_Free). The blood
; moons of midnight are played from elsewhere, and stay.
; r3 = sky manager, r26, r27 and r31 = what is short
fpvPanic:
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bne fpvPanic_Original
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
mr r3, r26
mr r4, r27
mr r5, r31
bla import.coreinit.hook_FpvPanic
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
blr
fpvPanic_Original:
lis r12, Sky_startPanic@ha ; replaced call
addi r12, r12, Sky_startPanic@l
mtctr r12
bctr

0x02C2C7AC = bla fpvPanic
0x0364C2D0 = Sky_startPanic:
0x037FBC2C = Resources_forgetUnused:

; ==================================================================================
; What the screen shows during a flight.

; The prompts for the buttons (Take, Climb, Talk...) are asked for again at every frame: refuse them.
; r3 = their screen, r4 = which one
fpvPrompt:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvPrompt_Original
lis r12, fpvInteract@ha
lwz r12, fpvInteract@l(r12)
cmpwi r12, 1
beq fpvPrompt_Offered
li r3, 0
blr
fpvPrompt_Offered:
mflr r0
stwu r1, -0x20(r1)
stw r0, 0x24(r1)
bla import.coreinit.hook_FpvPrompt
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
fpvPrompt_Original:
mflr r0 ; replaced instruction
lis r12, Prompt_ask_Continue@ha
addi r12, r12, Prompt_ask_Continue@l
mtctr r12
bctr

0x02F93A0C = ba fpvPrompt
0x02F93A10 = Prompt_ask_Continue:

; Whether an actor offers an action to Link: a list of conditions, on his distance, his side, what is on the screen...
; Returns the first that isn't met, or -1. The drone reaches further than his arms, and checked the rest itself.
; r3 = the offer, r4 = whose
fpvOffer:
lis r12, fpvCircling@ha
addi r12, r12, fpvCircling@l
li r0, 8
fpvOffer_Circling:
lwz r11, 0(r12)
cmpwi r11, 0
beq fpvOffer_Free
cmplw r11, r4
beq fpvOffer_Never
addi r12, r12, 4
addic r0, r0, -1
cmpwi r0, 0
bne fpvOffer_Circling
b fpvOffer_Free
fpvOffer_Never:
li r3, 0 ; its first condition isn't met
blr
fpvOffer_Free:
lis r12, fpvInReach@ha
lwz r12, fpvInReach@l(r12)
cmplw r12, r4
bne fpvOffer_Original
lis r12, fpvInteract@ha
lwz r12, fpvInteract@l(r12)
cmpwi r12, 1
bne fpvOffer_Original
li r3, -1
blr
fpvOffer_Original:
stwu r1, -0x38(r1) ; replaced instruction
lis r12, Offer_check_Continue@ha
addi r12, r12, Offer_check_Continue@l
mtctr r12
bctr

0x035DFDA8 = ba fpvOffer
0x035DFDAC = Offer_check_Continue:

; The maps read where Link is, and which way he looks, from the same object (+0x58 and +0x64): give them another
; one, made so that the drone is there. r11, r3 and the numbers must be kept.
fpvMapPlace:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
lis r12, sPlayerPlace@ha
lwz r12, sPlayerPlace@l(r12) ; replaced instruction
bnelr
lis r12, fpvMapPoint@ha
addi r12, r12, fpvMapPoint@l
subi r12, r12, 0x58
blr

0x03078EDC = bla fpvMapPlace
0x03078F2C = bla fpvMapPlace
0x1046BDD8 = sPlayerPlace:


; ==================================================================================
; Sheikah bombs dropped from the drone, and the beam of the Guardians it shoots. Runs where Link's own handling of the bombs does, then goes on with it.
; The DLL says what to do, one thing at a time, until it answers 0. r3 = Link, 0 = in a scene where he does nothing

FPV_BOMB_DROP = 1
FPV_BOMB_DETONATE = 2
FPV_BOMB_THROW = 3
FPV_BOMB_BEAM = 4
FPV_BOMB_ARROW = 6
FPV_BOMB_READ = 5              ; a file of the game, for the sounds of the laser
FPV_BOMB_REMOVE = 7            ; the object thrown before
FPV_BOMB_SIGN = 8              ; sparks where lightning is about to strike, the same as on Link's metal
FPV_BOMB_SIGN_MOVE = 9
FPV_BOMB_SIGN_STOP = 10
FPV_BOMB_SPARKS = 12           ; the picture of FPV_BOMB_SIGN once more, it doesn't last
FPV_BOMB_PLAY = 13             ; an animation of an actor, by its name in fpvShotName
FPV_BOMB_PUSH = 15             ; a blow, the first numbers of FpvBombSpeed, at the point in FpvBombMtx
FPV_BOMB_LOOSEN = 16           ; what was held by the ground can move, like when Link pulls it out
FPV_BOMB_SIGNAL = 17           ; an actor tells the ones it is linked to on the map that it was used
FPV_BOMB_OUT = 18              ; a body leaves the world for a moment
FPV_BOMB_BACK = 19             ; and comes back: the game looks again at what it touches
FPV_BOMB_PLACE = 20            ; a body is put somewhere, and gets a speed
FPV_BOMB_FREE = 21             ; the game forgets the files it doesn't use
FPV_BOMB_STASIS = 14           ; an actor stops in time, or moves again: the message is the first number of FpvBombSpeed
FPV_BOMB_LIGHTNING = 11        ; at the first three numbers of FpvBombSpeed

; Room to read it, far behind the code of the graphic packs. The DLL has the same numbers.
FPV_FILE = 0x01BF0000
FpvFileResult = 0x00
FpvFileHandle = 0x04
FpvFileStep = 0x08             ; 1 = open, 2 = read, 3 = close
FpvFilePath = 0x40
FpvFileMode = 0xC0
FpvFileClient = 0x100
FpvFileBlock = 0x1800
FpvFileData = 0x4000
FPV_FILE_PART = 0x7FC0

FpvBomb = 0x20
FpvBombThere = FpvBomb + 0x00  ; of the round one, then of the cube
FpvBombWait = FpvBomb + 0x08   ; recharging, same order
FpvBombSlot = FpvBomb + 0x10
FpvBombActor = FpvBomb + 0x14  ; just made
FpvBombBody = FpvBomb + 0x18
FpvBombSpeed = FpvBomb + 0x1C
FpvBombMtx = FpvBomb + 0x28
FpvBeamActor = FpvBomb + 0x58  ; just made
FpvBeamInfo = 0x80             ; what the game wants to know to make an actor
FpvBeamKey = 0x150
FpvBeamAccess = 0x15C          ; the game's way to hold on to it

; Name of what is shot, how it flies if it is an arrow, else its speed if it has to be thrown. Written by the DLL, which has the same sizes.
fpvShotName:
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
fpvArrowInfo:
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
.int 0,0,0,0
fpvShotSpeed:
.int 0,0,0
fpvShotThrown: ; 1 = a projectile of the game, 2 = an ordinary object
.int 0
fpvShotPower:
.int 0
fpvShotGrowth:
.int 0
fpvShotRange:
.int 0
fpvIsArrow:
.int 0
fpvSign: ; the game's hold on the effect, then on its sound
.int 0,0,0,0
fpvMinusOne:
.float -1
fpvSignName:
.int 0x4368656D,0x6963616C,0x5F4C6967,0x68746E69,0x6E675369,0x676E0000 ; Chemical_LightningSign, the sound
fpvSparksName:
.int 0x4368656D,0x6963616C,0x5F4C6967,0x68746E69,0x6E675369,0x676E5F4F,0x54000000 ; Chemical_LightningSign_OT

fpvBombs:
stwu r1, -0x170(r1)
mflr r0
stw r0, 0x174(r1)
stw r3, 0x10(r1)
stw r31, 0x14(r1)
li r0, 0
stw r0, FpvBombActor(r1)
stw r0, FpvBeamActor(r1)
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bne fpvBombs_Done

fpvBombs_Loop:
lis r31, sWeaponMgr@ha
lwz r31, sWeaponMgr@l(r31)
cmpwi r31, 0
beq fpvBombs_Done
mr r3, r31
li r4, 0
bl Bomb_exists
stw r3, FpvBombThere(r1)
mr r3, r31
li r4, 1
bl Bomb_exists
stw r3, FpvBombThere + 4(r1)
mr r3, r31
li r4, 0
bl Bomb_isRecharging
stw r3, FpvBombWait(r1)
mr r3, r31
li r4, 1
bl Bomb_isRecharging
stw r3, FpvBombWait + 4(r1)

addi r3, r1, FpvBomb
lis r4, fpvShotName@ha
addi r4, r4, fpvShotName@l
bla import.coreinit.hook_FpvBombs
subfic r0, r3, FPV_BOMB_ARROW ; 0 = an arrow
lis r12, fpvIsArrow@ha
stw r0, fpvIsArrow@l(r12)
cmpwi r3, FPV_BOMB_ARROW
beq fpvBombs_Beam
cmpwi r3, FPV_BOMB_DROP
beq fpvBombs_Drop
cmpwi r3, FPV_BOMB_DETONATE
beq fpvBombs_Detonate
cmpwi r3, FPV_BOMB_BEAM
beq fpvBombs_Beam
cmpwi r3, FPV_BOMB_READ
beq fpvBombs_Read
cmpwi r3, FPV_BOMB_REMOVE
beq fpvBombs_Remove
cmpwi r3, FPV_BOMB_SIGN
beq fpvBombs_Sign
cmpwi r3, FPV_BOMB_SIGN_MOVE
beq fpvBombs_SignMove
cmpwi r3, FPV_BOMB_SIGN_STOP
beq fpvBombs_SignStop
cmpwi r3, FPV_BOMB_LIGHTNING
beq fpvBombs_Lightning
cmpwi r3, FPV_BOMB_SPARKS
beq fpvBombs_Sparks
cmpwi r3, FPV_BOMB_PLAY
beq fpvBombs_Play
cmpwi r3, FPV_BOMB_STASIS
beq fpvBombs_Stasis
cmpwi r3, FPV_BOMB_PUSH
beq fpvBombs_Push
cmpwi r3, FPV_BOMB_LOOSEN
beq fpvBombs_Loosen
cmpwi r3, FPV_BOMB_SIGNAL
beq fpvBombs_Signal
cmpwi r3, FPV_BOMB_OUT
beq fpvBombs_Out
cmpwi r3, FPV_BOMB_BACK
beq fpvBombs_Back
cmpwi r3, FPV_BOMB_PLACE
beq fpvBombs_Place
cmpwi r3, FPV_BOMB_FREE
beq fpvBombs_Free
cmpwi r3, FPV_BOMB_THROW
bne fpvBombs_Done

lwz r3, FpvBombBody(r1)
addi r4, r1, FpvBombSpeed
bl RigidBody_setLinearVelocity
b fpvBombs_Loop

fpvBombs_Loosen:
lwz r3, FpvBombBody(r1)
li r4, 0 ; it moves by itself, 1 = never
bl RigidBody_changeMotionType
b fpvBombs_Loop

fpvBombs_Out:
lwz r3, FpvBombBody(r1)
bl RigidBody_removeFromWorld
b fpvBombs_Loop

fpvBombs_Place:
lwz r3, FpvBombBody(r1)
addi r4, r1, FpvBombMtx
li r5, 1
bl RigidBody_setTransform
lwz r3, FpvBombBody(r1)
addi r4, r1, FpvBombSpeed
bl RigidBody_setLinearVelocity
b fpvBombs_Loop

fpvBombs_Free:
bl Resources_forgetUnused
b fpvBombs_Loop

fpvBombs_Back:
lwz r3, FpvBombBody(r1)
bl RigidBody_addToWorld
b fpvBombs_Loop

fpvBombs_Signal:
lwz r3, FpvBombBody(r1)
bl Actor_signal
b fpvBombs_Loop

fpvBombs_Push:
lwz r3, FpvBombBody(r1)
addi r4, r1, FpvBombSpeed
addi r5, r1, FpvBombMtx
bl RigidBody_applyPointImpulse
b fpvBombs_Loop

fpvBombs_Remove:
lwz r3, FpvBombBody(r1)
li r4, 1 ; like the game's "Delete" action
li r5, 0
li r6, 0
bl Actor_delete
b fpvBombs_Loop

; Like an action of an enemy does it: the actor is the first word of the action
fpvBombs_Play:
addi r3, r1, FpvBombBody
lis r4, fpvShotName@ha
addi r4, r4, fpvShotName@l
li r5, 1 ; not again if it is already playing
li r6, 0
li r7, 0
lis r12, fpvMinusOne@ha
lfs f1, fpvMinusOne@l(r12)
bl Action_playAnimation
b fpvBombs_Loop

; Like the "stop time" action of the game's events
fpvBombs_Stasis:
lis r12, sRunes@ha
lwz r12, sRunes@l(r12)
cmpwi r12, 0
beq fpvBombs_Loop
lwz r3, 0x94(r12) ; what looks after everything that is stopped
cmpwi r3, 0
beq fpvBombs_Loop
lwz r12, 0(r3)
lwz r12, 0x14(r12)
lwz r4, FpvBombBody(r1)
lwz r5, FpvBombSpeed(r1)
li r6, 0
mtctr r12
bctrl
b fpvBombs_Loop

fpvBombs_Sign:
lis r6, fpvSign@ha
addi r6, r6, fpvSign@l
li r0, 0
stw r0, 0(r6)
stw r0, 4(r6)
stw r0, 8(r6)
stw r0, 0xC(r6)
lis r12, sEffects@ha
lwz r12, sEffects@l(r12)
cmpwi r12, 0
beq fpvBombs_Loop
lwz r3, 0x1C(r12)
lis r4, fpvSignName@ha
addi r4, r4, fpvSignName@l
li r5, 1 ; the sound
; too far away for a bl
lis r12, Effect_start@ha
addi r12, r12, Effect_start@l
mtctr r12
bctrl
fpvBombs_Sparks:
lis r12, sEffects@ha
lwz r12, sEffects@l(r12)
cmpwi r12, 0
beq fpvBombs_Loop
lwz r3, 0x1C(r12)
lis r4, fpvSparksName@ha
addi r4, r4, fpvSparksName@l
li r5, 0 ; what is seen
lis r6, fpvSign@ha
addi r6, r6, fpvSign@l
lis r12, Effect_start@ha
addi r12, r12, Effect_start@l
mtctr r12
bctrl
fpvBombs_SignMove:
lis r3, fpvSign@ha
addi r3, r3, fpvSign@l
lis r12, Effect_isThere@ha
addi r12, r12, Effect_isThere@l
mtctr r12
bctrl
cmpwi r3, 0
beq fpvBombs_Loop
lis r3, fpvSign@ha
addi r3, r3, fpvSign@l
addi r4, r1, FpvBombMtx
lis r12, Effect_place@ha
addi r12, r12, Effect_place@l
mtctr r12
bctrl
b fpvBombs_Loop

fpvBombs_SignStop:
lis r3, fpvSign@ha
addi r3, r3, fpvSign@l
lis r12, Effect_fade@ha
addi r12, r12, Effect_fade@l
mtctr r12
bctrl
b fpvBombs_Loop

; What the game does when lightning strikes a tree: flash, shock wave and fire
fpvBombs_Lightning:
lis r12, sWorldMgr@ha
lwz r12, sWorldMgr@l(r12)
cmpwi r12, 0
beq fpvBombs_Loop
lwz r0, 0x45C(r12) ; how many managers it has
cmplwi r0, 3
ble fpvBombs_Loop
lwz r12, 0x464(r12)
lwz r3, 0xC(r12)
addi r4, r1, FpvBombSpeed
bl Lightning_strike
b fpvBombs_Loop

fpvBombs_Drop:
mr r3, r31
lwz r4, FpvBombSlot(r1)
addi r5, r1, FpvBombMtx
mr r6, r4
li r7, 0 ; not in Link's hands
bl Bomb_create
stw r3, FpvBombActor(r1)
b fpvBombs_Loop

fpvBombs_Detonate:
mr r3, r31
lwz r4, FpvBombSlot(r1)
bl Bomb_isDetonating
cmpwi r3, 0
bne fpvBombs_Loop
mr r3, r31
lwz r4, FpvBombSlot(r1)
bl Bomb_detonate
b fpvBombs_Loop

fpvBombs_Read:
lis r31, FPV_FILE@h
lwz r0, FpvFileStep(r31)
cmpwi r0, 2
beq fpvBombs_ReadPart
cmpwi r0, 3
beq fpvBombs_ReadClose
addi r3, r31, FpvFileClient
li r4, 0
bla import.coreinit.FSAddClient
addi r3, r31, FpvFileBlock
bla import.coreinit.FSInitCmdBlock
addi r3, r31, FpvFileClient
addi r4, r31, FpvFileBlock
addi r5, r31, FpvFilePath
addi r6, r31, FpvFileMode
addi r7, r31, FpvFileHandle
li r8, -1
bla import.coreinit.FSOpenFile
stw r3, FpvFileResult(r31)
b fpvBombs_Loop

fpvBombs_ReadPart:
addi r3, r31, FpvFileClient
addi r4, r31, FpvFileBlock
addi r5, r31, FpvFileData
li r6, 1
li r7, FPV_FILE_PART
lwz r8, FpvFileHandle(r31)
li r9, 0
li r10, -1
bla import.coreinit.FSReadFile
stw r3, FpvFileResult(r31)
b fpvBombs_Loop

fpvBombs_ReadClose:
lwz r5, FpvFileHandle(r31)
cmpwi r5, 0
beq fpvBombs_ReadEnd
addi r3, r31, FpvFileClient
addi r4, r31, FpvFileBlock
li r6, -1
bla import.coreinit.FSCloseFile
fpvBombs_ReadEnd:
addi r3, r31, FpvFileClient
li r4, -1
bla import.coreinit.FSDelClient
b fpvBombs_Loop

; Flies by itself along the third axis of its matrix. Link is its owner: it does not hit him.
fpvBombs_Beam:
li r0, 0
stw r0, FpvBeamInfo(r1)
lis r12, ActorInfo_vtable@ha
addi r12, r12, ActorInfo_vtable@l
stw r12, FpvBeamInfo + 0xC8(r1)
addi r3, r1, FpvBeamInfo + 4
bl ActorInfo_init
lis r12, ActorInfo_matrixKey@ha
addi r12, r12, ActorInfo_matrixKey@l
stw r12, FpvBeamKey(r1)
lis r12, SafeString_vtable@ha
addi r12, r12, SafeString_vtable@l
stw r12, FpvBeamKey + 4(r1)
addi r3, r1, FpvBeamInfo + 4
addi r4, r1, FpvBombMtx
addi r5, r1, FpvBeamKey
li r6, 0x30
li r7, 7
bl ActorInfo_add
lis r12, fpvShotThrown@ha
lwz r12, fpvShotThrown@l(r12)
cmpwi r12, 1
bne fpvBombs_Make
lis r12, ActorInfo_powerKey@ha
addi r12, r12, ActorInfo_powerKey@l
stw r12, FpvBeamKey(r1)
addi r3, r1, FpvBeamInfo + 4
lis r4, fpvShotPower@ha
addi r4, r4, fpvShotPower@l
addi r5, r1, FpvBeamKey
li r6, 4
li r7, 0
bl ActorInfo_add
lis r12, ActorInfo_growthKey@ha
addi r12, r12, ActorInfo_growthKey@l
stw r12, FpvBeamKey(r1)
addi r3, r1, FpvBeamInfo + 4
lis r4, fpvShotGrowth@ha
addi r4, r4, fpvShotGrowth@l
addi r5, r1, FpvBeamKey
li r6, 4
li r7, 2
bl ActorInfo_add
lis r12, ActorInfo_rangeKey@ha
addi r12, r12, ActorInfo_rangeKey@l
stw r12, FpvBeamKey(r1)
addi r3, r1, FpvBeamInfo + 4
lis r4, fpvShotRange@ha
addi r4, r4, fpvShotRange@l
addi r5, r1, FpvBeamKey
li r6, 4
li r7, 2
bl ActorInfo_add
fpvBombs_Make:
lis r12, sActorMgr@ha
lwz r3, sActorMgr@l(r12)
lis r12, fpvShotName@ha
addi r4, r12, fpvShotName@l
lis r12, sActorHeaps@ha
lwz r12, sActorHeaps@l(r12)
lwz r5, 0x10(r12)
addi r6, r1, FpvBeamInfo
li r7, 1
li r8, 0
bl Actor_create
stw r3, FpvBeamActor(r1)
cmpwi r3, 0
beq fpvBombs_Loop
lis r12, fpvShotThrown@ha
lwz r12, fpvShotThrown@l(r12)
cmpwi r12, 2
beq fpvBombs_Wake ; not one of the game's projectiles
lwz r4, 0x10(r1)
bl Actor_setOwner
lis r12, fpvShotThrown@ha
lwz r12, fpvShotThrown@l(r12)
cmpwi r12, 0
beq fpvBombs_NotRod
lwz r3, FpvBeamActor(r1)
lhz r0, 0x90C(r3)
ori r0, r0, 8 ; the great rods shoot three at once
sth r0, 0x90C(r3)
b fpvBombs_Shooter
fpvBombs_NotRod:
lis r12, fpvIsArrow@ha
lwz r12, fpvIsArrow@l(r12)
cmpwi r12, 0
bne fpvBombs_Wake
lwz r3, FpvBeamActor(r1)
lis r12, fpvArrowInfo@ha
addi r4, r12, fpvArrowInfo@l
bl Arrow_setShot
fpvBombs_Shooter:
lwz r3, FpvBeamActor(r1)
lwz r4, 0x10(r1)
bl Arrow_setShooter
lwz r3, FpvBeamActor(r1)
lwz r4, 0x10(r1)
bl Arrow_setBow
fpvBombs_Wake:
li r0, 0 ; made asleep: wake it up
stb r0, FpvBeamAccess(r1)
stw r0, FpvBeamAccess + 4(r1)
stb r0, FpvBeamAccess + 8(r1)
addi r3, r1, FpvBeamAccess
lwz r4, FpvBeamActor(r1)
bl ActorAccess_take
addi r3, r1, FpvBeamAccess
addi r4, r1, FpvBombMtx
lis r12, fpvShotThrown@ha
lwz r5, fpvShotThrown@l(r12)
cmpwi r5, 0
beq fpvBombs_NotThrown
lis r12, fpvShotSpeed@ha
addi r5, r12, fpvShotSpeed@l
fpvBombs_NotThrown:
li r6, 0
li r7, 0
li r8, 0
li r9, 0
li r10, -1
bl ActorAccess_wake
addi r3, r1, FpvBeamAccess
li r4, 2
bl ActorAccess_release
b fpvBombs_Loop

fpvBombs_Done:
lwz r3, 0x10(r1)
lwz r31, 0x14(r1)
lwz r0, 0x174(r1)
mtlr r0
addi r1, r1, 0x170
cmpwi r3, 0
bne fpvBombs_Link
blr
fpvBombs_Link:
lis r12, Player_handleBombs@ha ; replaced call
addi r12, r12, Player_handleBombs@l
mtctr r12
bctr

0x02D16538 = bla fpvBombs

0x10463798 = sWeaponMgr:
0x02D9984C = Player_handleBombs:
0x02A2C538 = Bomb_create:
0x02A2C540 = Bomb_detonate:
0x02A2C600 = Bomb_exists:
0x02A2C680 = Bomb_isDetonating:
0x02A2CB18 = Bomb_isRecharging:
0x03489708 = RigidBody_setLinearVelocity:
0x0348C8FC = RigidBody_applyPointImpulse:
0x03489294 = RigidBody_changeMotionType:
0x03485E4C = RigidBody_addToWorld:
0x03485F68 = RigidBody_removeFromWorld:
0x0339A080 = Actor_signal:
0x1047C2B8 = sActorMgr:
0x10463F6C = sActorHeaps:
0x101AB5A4 = ActorInfo_vtable:
0x101AB674 = ActorInfo_matrixKey:
0x100969BC = ActorInfo_powerKey:  ; "AttackPower", a whole number
0x100969C8 = ActorInfo_growthKey: ; "ScaleTime", s?
0x1009699C = ActorInfo_rangeKey:  ; "Range", m
0x10263910 = SafeString_vtable:
0x031F9818 = ActorInfo_init:
0x031F9870 = ActorInfo_add:
0x037B5CB8 = Actor_create:
0x03797A04 = Actor_delete:
0x037946F0 = Action_playAnimation: ; r3 = action, r4 = name, r5 = ignore the same, r6 = slot, r7 = bank, f1 = blend
0x1046CD00 = sRunes:
0x1046DD70 = sEffects:
0x1047BE88 = sWorldMgr:
0x0383E968 = Effect_start:
0x0383F634 = Effect_isThere:
0x0383F49C = Effect_place:
0x0383F67C = Effect_fade:
0x0366AF7C = Lightning_strike:
0x02002B4C = Actor_setOwner:
0x02005154 = Arrow_setShot:
0x02005044 = Arrow_setShooter:
0x020050FC = Arrow_setBow:
0x031F9DC0 = ActorAccess_take:
0x030E0E24 = ActorAccess_wake:
0x031F9D70 = ActorAccess_release:

; Yunobo, thrown by the drone, landed: where does he jump to? r30 = him, the answer is in the caller's frame.
fpvJumpBack:
mr r3, r30
addi r4, r1, 8
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
bla import.coreinit.hook_FpvJumpBack
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
lfs f11, 0x204(r30) ; replaced instruction
blr

0x0214E50C = bla fpvJumpBack

; Yunobo tells the maps where he is, and they would keep his face once he is gone. Not the one the drone threw.
; r3 = what does it, it begins with the actor
fpvYunoboIcon:
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bne fpvYunoboIcon_Original
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
stw r3, 0x10(r1)
lwz r3, 0(r3)
bla import.coreinit.hook_FpvIsThrown
cmpwi r3, 1
lwz r3, 0x10(r1)
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
beqlr
fpvYunoboIcon_Original:
mflr r0 ; replaced instruction
lis r12, YunoboIcon_Continue@ha
addi r12, r12, YunoboIcon_Continue@l
mtctr r12
bctr

0x029E5130 = ba fpvYunoboIcon
0x029E5134 = YunoboIcon_Continue:

; A bomb too far from Link vanishes. "How far is it?": right next to him, during a flight.
fpvBombDistance:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvBombDistance_Original
lis r12, const_0@ha
lfs f1, const_0@l(r12)
blr
fpvBombDistance_Original:
lis r12, Bomb_distance@ha ; replaced call
addi r12, r12, Bomb_distance@l
mtctr r12
bctr

0x02A2C9AC = bla fpvBombDistance
0x02A2C550 = Bomb_distance:


; ==================================================================================
; Enemies rammed by the drone. Every frame each of them asks whether it hurt itself falling: when it did
; not, the DLL may answer that the drone hit it. The game then does all the rest, as for a fall.
; r3 = its damage manager, r4 to r9 = where the answer goes

FpvRamArgs = 0x10

fpvRam:
stwu r1, -0x40(r1)
mflr r0
stw r0, 0x44(r1)
stw r3, FpvRamArgs + 0x00(r1)
stw r4, FpvRamArgs + 0x04(r1)
stw r5, FpvRamArgs + 0x08(r1)
stw r6, FpvRamArgs + 0x0C(r1)
stw r7, FpvRamArgs + 0x10(r1)
stw r8, FpvRamArgs + 0x14(r1)
stw r9, FpvRamArgs + 0x18(r1)
bl Damage_checkFall
cmpwi r3, 0
bne fpvRam_Done
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvRam_Done
addi r3, r1, FpvRamArgs
bla import.coreinit.hook_FpvRam
fpvRam_Done:
lwz r0, 0x44(r1)
mtlr r0
addi r1, r1, 0x40
blr

0x02AEE7BC = bla fpvRam
0x02AED8BC = Damage_checkFall:

; ==================================================================================
; Enemies hurt by an attack: the DLL makes the bombs and the laser of the drone stronger, or weaker.
; The game has two checks for it. r3 = damage manager, r4 = where the damage is written; answer 0 = not hurt.

fpvDamageHit:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
stw r3, 0x10(r1)
stw r4, 0x14(r1)
bl Damage_checkHit
b fpvDamage_Checked

fpvDamageOther:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
stw r3, 0x10(r1)
stw r4, 0x14(r1)
bl Damage_checkOther

fpvDamage_Checked:
stw r3, 0x18(r1)
cmpwi r3, 0
beq fpvDamage_Done
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bne fpvDamage_Done
lwz r3, 0x10(r1)
lwz r4, 0x50(r3) ; which attack
cmpwi r4, 0
li r0, 0
blt fpvDamage_Tell
lwz r3, 0x8(r3)
bl Damage_getAttack
mr r0, r3
fpvDamage_Tell:
mr r3, r0
lwz r4, 0x14(r1)
lwz r5, 0x10(r1)
bla import.coreinit.hook_FpvDamage
cmpwi r3, 1
bne fpvDamage_Done
li r0, 0 ; Link, hidden near the drone, doesn't feel what it shoots
stw r0, 0x18(r1)
fpvDamage_Done:
lwz r3, 0x18(r1)
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
blr

0x02AEE1D0 = bla fpvDamageHit
0x02AEE514 = bla fpvDamageOther
0x02AEB1E4 = Damage_checkHit:
0x02AECEA4 = Damage_checkOther:
0x02C1974C = Damage_getAttack:

; ==================================================================================
; Air rises above a fire: the DLL learns where, each time the game updates it. r30 = this rising air

fpvUpdraft:
lbz r10, 0x41(r30) ; replaced instruction
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bnelr
mr r3, r30
lis r12, import.coreinit.hook_FpvUpdraft@ha
addi r12, r12, import.coreinit.hook_FpvUpdraft@l
mtctr r12
bctr

0x0362C8E4 = bla fpvUpdraft

; ==================================================================================
; A model was just animated: the DLL puts a radio in Link's hands. r31 = the model, any other one is left alone.

fpvSkeleton:
lbz r10, 0xc4(r31) ; replaced instruction
lis r12, fpvActive@ha
lwz r12, fpvActive@l(r12)
cmpwi r12, 1
bnelr
mr r3, r31
lis r12, import.coreinit.hook_FpvSkeleton@ha
addi r12, r12, import.coreinit.hook_FpvSkeleton@l
mtctr r12
bctr

0x03997268 = bla fpvSkeleton

; ==================================================================================
; The game finished a picture: the DLL notes where everything is in it, to draw over that one and not over another.

fpvSwap:
stwu r1, -0x20(r1)
mflr r0
stw r0, 0x24(r1)
bla import.coreinit.hook_FpvSwap
lwz r0, 0x24(r1)
mtlr r0
addi r1, r1, 0x20
lis r12, import.gx2.GX2SwapScanBuffers@ha
addi r12, r12, import.gx2.GX2SwapScanBuffers@l
mtctr r12
bctr

0x0309D13C = bla fpvSwap
0x031FAB1C = bla fpvSwap
