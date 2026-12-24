const fs=require('node:fs'),es=require('esbuild');
const build=(name,platform)=>es.buildSync({entryPoints:['shot-sim/'+name+'.js'],nodePaths:[require('node:path').resolve('shot-sim/node_modules')],bundle:true,minify:true,platform,write:false}).outputFiles[0].text;
const samples=fs.readFileSync('Shooter-14.csv','utf8').trim().split(/\r?\n/).slice(1).map(line=>{let a=line.split(',');return [+a[1],+a[4],+a[5]]});
const html=fs.readFileSync('shot-sim/template.html','utf8').replace('BINARY',fs.readFileSync('shot-sim/cad.gz').toString('base64')).replace('OBSERVED',JSON.stringify(samples)).replace('APP_CODE',()=>build('app','browser'));
fs.writeFileSync('Hive-Lab.html',html);
fs.mkdirSync('tmp',{recursive:true});fs.writeFileSync('tmp/test.cjs',build('check','node'));
require('../tmp/test.cjs')
