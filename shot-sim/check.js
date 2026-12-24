import fs from 'node:fs';
import zlib from 'node:zlib';
import assert from 'node:assert/strict';
import {unpack,table,flight,aim} from './physics.js';
unpack(Uint8Array.from(zlib.gunzipSync(fs.readFileSync('shot-sim/cad.gz'))).buffer,()=>{});
const java=fs.readFileSync('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/ShotTable.java','utf8');
const javaRows=java.split('ShotTable HIVE_V1 =')[1].split('});')[0];
assert.deepEqual([...javaRows.matchAll(/\{(\d+), (\d+), ([.\d]+)\}/g)].map(m=>m.slice(1).map(Number)),table);
const samples=fs.readFileSync('Shooter-14.csv','utf8').trim().split(/\r?\n/).slice(1).map(line=>line.split(',').slice(0,6).map(Number));
const csv=['range_in,model_tps,flight_to_center_sec,fit_band,clear_entries_of_14'];
for(const [d,p,t] of table){
 assert.equal(flight(d,p,70.5,10.5).status,'Clear entry');
 const count=samples.filter(([,nom,,,speed,angle])=>flight(d,p*speed/(nom*.00356134),angle,10.5).status==='Clear entry').length;
 csv.push([d,p,t,p>=1470&&p<=1620?'within TPS band':'extrapolated',count].join(','));
}
for(let d=36;d<=90;d+=.5){
 const r=aim(d,0,0);assert.equal(flight(d,r.tps,70.5,10.5).status,'Clear entry');
}
for(const side of [-40,-20,0,20,40]){
 const r=aim(48,side,0);
 assert.equal(flight(48,r.tps,70.5,10.5,side,0,r.yaw).status,'Clear entry');
 if(Math.abs(side)===20)assert.equal(r.tps,1538);
}
assert.equal(aim(36,0,10),null);
assert.equal(aim(90,0,-10),null);
assert.equal(flight(48,1100,70.5,10.5).status,'Miss');
assert.equal(flight(48,1524,70.5,10.5,40).status,'Miss');
fs.writeFileSync('Hive-v1.csv',csv.join('\n')+'\n');
console.log('Java rows, 109 stationary ranges, five strafes and misses passed.');
