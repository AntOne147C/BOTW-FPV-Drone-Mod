[BotwFpv_V208]
moduleMatches = 0x6267BFD0

; Game side of the mod, for BOTW v208 only. The hook_Fpv* functions are in src/hooks.cpp.
; Hook sites and several routines come from BetterVR (MIT, (c) 2021 Crementif), see THIRD_PARTY.md.

.origin = codecave

; Set to 1 by the DLL. While it is 0 (Cemu started without the mod) the camera stays untouched.
fpvActive:
.int 0
; Set to 1 while Link follows the drone. Must stay right after fpvActive.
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


; ==================================================================================
; Every physics step of a character: move the drone, casting the rays the DLL asks for.
; r31 = character controller

FPV_CAST_RAY = 0x4650
FPV_MOVE_LINK = 0x4651

FpvScratch = 0x20
FpvRayFrom = FpvScratch + 0x00
FpvRayDelta = FpvScratch + 0x0C
FpvRayHit = FpvScratch + 0x18
FpvRayGroundHit = FpvScratch + 0x24
FpvRayExtraLayers = FpvScratch + 0x28
FpvRayLayers = FpvScratch + 0x30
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

; put Link somewhere else, the way BetterVR does it
fpvPhysicsStep_MoveLink:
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
cmpwi r12, 1
beqlr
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

; ==================================================================================
; What the screen shows during a flight.

; The prompts for the buttons (Take, Climb, Talk...) are asked for again at every frame: refuse them.
; r3 = their screen, r4 = which one
fpvPrompt:
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
cmpwi r12, 1
bne fpvPrompt_Original
li r3, 0
blr
fpvPrompt_Original:
mflr r0 ; replaced instruction
lis r12, Prompt_ask_Continue@ha
addi r12, r12, Prompt_ask_Continue@l
mtctr r12
bctr

0x02F93A0C = ba fpvPrompt
0x02F93A10 = Prompt_ask_Continue:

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
; The DLL says what to do, one thing at a time, until it answers 0. r3 = Link

FPV_BOMB_DROP = 1
FPV_BOMB_DETONATE = 2
FPV_BOMB_THROW = 3
FPV_BOMB_BEAM = 4
FPV_BOMB_READ = 5              ; a file of the game, for the sounds of the laser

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

fpvBeamName:
.string "GuardianBeam"
.align 4

fpvBombs:
stwu r1, -0x170(r1)
mflr r0
stw r0, 0x174(r1)
stw r3, 0x10(r1)
stw r31, 0x14(r1)
li r0, 0
stw r0, FpvBombActor(r1)
stw r0, FpvBeamActor(r1)
lis r12, fpvBlockEvents@ha
lwz r12, fpvBlockEvents@l(r12)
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
bla import.coreinit.hook_FpvBombs
cmpwi r3, FPV_BOMB_DROP
beq fpvBombs_Drop
cmpwi r3, FPV_BOMB_DETONATE
beq fpvBombs_Detonate
cmpwi r3, FPV_BOMB_BEAM
beq fpvBombs_Beam
cmpwi r3, FPV_BOMB_READ
beq fpvBombs_Read
cmpwi r3, FPV_BOMB_THROW
bne fpvBombs_Done

lwz r3, FpvBombBody(r1)
addi r4, r1, FpvBombSpeed
bl RigidBody_setLinearVelocity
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
lis r12, sActorMgr@ha
lwz r3, sActorMgr@l(r12)
lis r12, fpvBeamName@ha
addi r4, r12, fpvBeamName@l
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
lwz r4, 0x10(r1)
bl Actor_setOwner
li r0, 0 ; made asleep: wake it up
stb r0, FpvBeamAccess(r1)
stw r0, FpvBeamAccess + 4(r1)
stb r0, FpvBeamAccess + 8(r1)
addi r3, r1, FpvBeamAccess
lwz r4, FpvBeamActor(r1)
bl ActorAccess_take
addi r3, r1, FpvBeamAccess
addi r4, r1, FpvBombMtx
li r5, 0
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
0x1047C2B8 = sActorMgr:
0x10463F6C = sActorHeaps:
0x101AB5A4 = ActorInfo_vtable:
0x101AB674 = ActorInfo_matrixKey:
0x10263910 = SafeString_vtable:
0x031F9818 = ActorInfo_init:
0x031F9870 = ActorInfo_add:
0x037B5CB8 = Actor_create:
0x02002B4C = Actor_setOwner:
0x031F9DC0 = ActorAccess_take:
0x030E0E24 = ActorAccess_wake:
0x031F9D70 = ActorAccess_release:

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
