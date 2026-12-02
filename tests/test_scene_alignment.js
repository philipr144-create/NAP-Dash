const assert=require('assert');
const core=require('../scene/scene-core.js');
const plan={lanes:[{idx:1,prob:.95,pts:[[0,-1.5,0],[5,-1.25,0],[10,-1,0],[15,-.75,0]]},{idx:2,prob:.96,pts:[[0,2.3,0],[5,2.55,0],[10,2.8,0],[15,3.05,0]]}]};
const lanes=core.computeLaneTelemetry(plan);assert(lanes.lanePairReliable);assert(Math.abs(lanes.laneWidthM-3.8)<.001);
const a=new core.MapAnchor();a.geometry={origin:{lat:40,lon:-90},roads:[]};a.filter=[0,0];a.heading=0;
a.pose={gps:{lat:40,lon:-90,bearing_deg:0,speed_mps:0},source_mono:1,source_age_s:0,received:0,bearing:0,yaw_rate_deg_s:0,layer:0};
a.road={center:[0,0],bearing:4,width:7,lanes:2,oneway:false,highway:'residential',way:'1',distance:0};a.updateVehicleState({},lanes);
let f;for(let i=0;i<=300;i++){const now=i*16;a.pose.received=now;f=a.frame(now);}
assert(f.displayLaneAligned);assert(Math.abs(core.angleDelta(4*Math.PI/180,f.bearing*Math.PI/180)*180/Math.PI-lanes.laneYawDeg)<.15);
assert.equal(f.geographicBearing,0);assert(Math.abs(f.displayYawCorrectionDeg)<=8);assert(Math.abs(f.displayLaneWidthM-3.8)<.05);
assert(Math.abs(a.correction[0]-(3.75/2+lanes.inLaneOffsetM))<.25);
// A single line or contradictory pair must not claim a model-aligned road.
const single=core.computeLaneTelemetry({lanes:[plan.lanes[0]]});assert(!single.lanePairReliable);
a.updateVehicleState({},single);for(let i=301;i<500;i++){a.pose.received=i*16;f=a.frame(i*16)}
assert(!f.displayLaneAligned);assert(Math.abs(f.displayYawCorrectionDeg)<.05);assert.equal(f.displayLaneWidthM,null);
assert(!core.computeLaneTelemetry({lanes:[plan.lanes[0],{...plan.lanes[1],prob:.6}]}).lanePairReliable);
assert(!core.computeLaneTelemetry({lanes:[plan.lanes[0],{...plan.lanes[1],pts:[[0,2.3,0],[15,10,0]]}]}).lanePairReliable);
assert(!core.normalize({state_age_ms:3000,plan}).laneTelemetry.lanePairReliable);
a.pose.received=0;assert(!a.frame(10000).valid);
console.log('Model-lane alignment: tangent/width convergence, geographic pose preserved, confidence/staleness gates, fade-out passed.');

const {replay}=require('./scene_turn_fixture');
for(const fps of [2,5,10,30,60]){const r=replay(core,{fps}).summary;assert(r.final_error_m<.15);assert(r.max_heading_error_after_turn_deg<.01);}
console.log('Existing turn-motion regression passed at 2, 5, 10, 30, and 60 FPS.');
