using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct CustomReserved0 @0x81c2f05a394cf4af {
  # A1M radar evidence derived from the Tiguan's factory ACC_19 target and weather CAN.
  schemaVersion @0 :UInt16 = 1;
  present @1 :Bool;
  fresh @2 :Bool;
  canValid @3 :Bool;
  trackId @4 :Int32 = -1;
  dRel @5 :Float32;       # m, radar reference offset removed
  vRel @6 :Float32;       # m/s, positive receding
  trackAge @7 :Float32;   # s
  movingFor @8 :Float32;  # s observed moving at or above the qualification speed
  radarTimeNs @9 :UInt64;
  rearFog @10 :Bool;
  wipers @11 :Bool;
  approachWarningNs @12 :UInt64;  # onset of current advisory, zero if absent (including older senders)
}

struct CustomReserved1 @0xaedffd8f31e7b55d {
  # Tiguan radar fusion. Published by radard, so that every drive can be audited.
  schemaVersion @0 :UInt16 = 4;
  mode @1 :UInt8;        # 1 while the fusion is on
  state @2 :UInt8;       # 0 no radar target, 1 rejected (camera only), 2 matched by the camera, 3 low speed, 4 radar only
  applied @3 :Bool;      # true when the planner follows the radar target, next to both camera leads
  radarPresent @4 :Bool;
  radarTrackId @5 :Int32 = -1;
  radarAge @6 :Float32;
  radarDRel @7 :Float32;
  radarVRel @8 :Float32;
  visionLeadPresent @9 :Bool;
  fusedLeadPresent @10 :Bool;
  fusedDRel @11 :Float32;
  fusedVRel @12 :Float32;
  radarOnlyLimited @13 :Bool;
  rearFog @14 :Bool;
  wipers @15 :Bool;

  # The factory ACC's request for the same vehicle. The planner only uses it to brake, see factory_acc.py
  factoryConfirmed @16 :Bool;  # active, and the camera or the object lists support the vehicle
  factoryAccel @17 :Float32;
  factoryDistance @18 :Float32;
  factoryGap @19 :Float32;
  factoryLimit @20 :Float32;   # m/s^2, the hardest braking that the vehicle can explain

  # With radarDRel, the lead that the planner follows when applied
  radarVLead @21 :Float32;
  radarALead @22 :Float32;
  radarALeadTau @23 :Float32;
}

struct CustomReserved2 @0xf35cc4560bbf6ec2 {
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
