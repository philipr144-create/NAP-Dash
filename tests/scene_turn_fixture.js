const fs=require('fs'),path=require('path');
const rad=Math.PI/180,R=6371000,origin={lat:37,lon:-92};
const geo=([e,n])=>({lat:origin.lat+n/R/rad,lon:origin.lon+e/(R*Math.cos(origin.lat*rad))/rad});
function truth(t){
 const speed=4,start=5,radius=8,d=Math.min(Math.PI/2,Math.max(0,(t-start)*speed/radius));
 if(t<start)return {xy:[1.75,.25+t*speed],heading:0,speed};
 const end=start+Math.PI/2*radius/speed;
 if(t<=end)return {xy:[1.75+radius*(1-Math.cos(d)),20.25+radius*Math.sin(d)],heading:d/rad,speed};
 return {xy:[9.75+(t-end)*speed,28.25],heading:90,speed};
}
function replay(Core,{fps=30,delay=.18,bias=[-3,2],start=0,lane=true}={}){
 const anchor=new Core.MapAnchor(),rows=[];let nextGps=start;
 const roads=[{way_id:'north',points:[[0,-100],[0,30]],width_m:7,lanes_mapped:lane?2:undefined,oneway:!lane,highway:'residential'},{way_id:'east',points:[[0,30],[200,30]],width_m:7,lanes_mapped:lane?2:undefined,oneway:!lane,highway:'residential'}];
 for(let t=start;t<=15;t+=1/fps){
  const actual=truth(t),sample=truth(Math.max(0,t-delay)),m={available:true,source_mono:100+t,source_age_s:0,speed_mps:actual.speed,yaw_deg:actual.heading+123};
  let p={display_motion:m};
  if(t+1e-5>=nextGps){
   nextGps=t+.2;
   p={...p,coordinate_system:'enu_m',geometry_id:'turn',origin,radius_m:480,roads,gps:{...geo(sample.xy.map((v,i)=>v+bias[i])),bearing_deg:sample.heading,speed_mps:4},source_mono:100+Math.max(0,t-delay),source_age_s:Math.min(t,delay),pose_contract:'geographic_display_v2'};
   if(!anchor.geometry)anchor.geometryUpdate(p,t*1000);else anchor.poseUpdate(p,t*1000);
  }else anchor.poseUpdate(p,t*1000);
  const f=anchor.frame(t*1000);if(f.valid)rows.push({t,...actual,offset:f.offset,bearing:f.bearing,bias:anchor.correction.slice(),road:anchor.selectedWay});
 }
 const moving=rows.filter(r=>r.t>9),headingError=Math.max(...moving.map(r=>Math.abs((r.bearing-r.heading+540)%360-180)));
 const straight=rows.filter(r=>r.t>9&&r.t<14),eastErrors=straight.map(r=>r.offset[0]-r.xy[0]);
 return {rows,summary:{fps,delay,start,lane,max_heading_error_after_turn_deg:headingError,post_turn_along_road_drift_m:Math.max(...eastErrors)-Math.min(...eastErrors),final_error_m:Math.hypot(...rows.at(-1).offset.map((v,i)=>v-rows.at(-1).xy[i])),final_bias:rows.at(-1).bias}};
}
module.exports={replay,truth,geo,origin};
