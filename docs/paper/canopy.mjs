// Analyze the unblended texel centres. Supply the probe's raw buffer to regenerate the plate.
import fs from 'node:fs';
import {deflateSync,crc32} from 'node:zlib';
import assert from 'node:assert/strict';
const rows=fs.readFileSync('data/canopy.csv','utf8').trim().split(/\r?\n/).slice(1).map(s=>s.split(',').map(Number));
const days=fs.readFileSync('data/phenology.csv','utf8').trim().split(/\r?\n/).slice(1).map(s=>s.split(',').map(Number));
assert.equal(rows.length,64*17*7);
const base=new Map(rows.filter(r=>r[2]===64).map(r=>[r[0]*17+r[1],r]));
const sheds=[0,1,2,5,16,17,19,25,26,27];
for(const bare of [false,true]){
    const index=bare?7:5;
    console.log(bare?'Bark endpoint, deciduous only':'Full mask, all assets');
    console.log('side poses | [fixed, adaptive]: vanished, signed and absolute mean area errors (percentage points)');
    for(const n of [64,32,16,8,4,2,1]){
        const sample=rows.filter(r=>r[2]===n && (!bare||sheds.includes(r[0]%32)));
        const report=[index,index+1].map(k=>{
            const err=sample.map(r=>r[k]/(n*n)-base.get(r[0]*17+r[1])[k]/4096);
            const mean=f=>(100*err.reduce((a,x)=>a+f(x),0)/err.length).toFixed(3);
            return [sample.filter(r=>r[k]===0).length,mean(x=>x),mean(Math.abs)];
        });
        // Optimum absolute area error among nonempty binary masks, ignoring shape.
        const lower=sample.reduce((s,r)=>{
            const a=base.get(r[0]*17+r[1])[index]/4096;
            return s+Math.abs(Math.max(1,Math.round(a*n*n))/(n*n)-a);
        },0);
        console.log(n,sample.length,report,'nonempty lower bound',(100*lower/sample.length).toFixed(3));
    }
}
console.log('Maximum ideal maple events/s at 8 m/s:',days.reduce((a,b)=>a[7]>b[7]?a:b));
console.log('MiB per atlas',194*6*4*21845/2**20);
if(process.argv[2]) plate(fs.readFileSync(process.argv[2]));
function plate(data){
    assert.equal(data.length,194*21845*24);
    const layer=l=>l*21845*6;
    const ids=[0,2,17,19,11,26];
    const W=ids.length*144,H=4*128;
    const buf=Buffer.alloc(H*(1+3*W));
    const ink=[26,57,65],bark=[134,58,27],green=[0,117,101],paper=[239,245,245];
    for(let i=0;i<ids.length;i++){
        const s=ids[i];
        for(let row=0;row<4;row++)for(let y=0;y<128;y++)for(let x=0;x<144;x++) {
            const v=row===3?10:0;
            const f=v===0?s*8:68*8+s*9+v-8-32;
            const sub=f%8, start=layer(32+(f>>3))+64*((sub%2)+6*(sub>>2)+((sub>>1)&1)*768);
            const u=x-8;
            let col=paper;
            if(u>=0&&u<128){
                const p=4*(start+Math.floor(y/2)*768+Math.floor(u/2));
                const leaf=4*(layer(s)+384+u+(127-y)*768);
                if(row===0 && data[leaf+3])col=ink.map(c=>c+(255-data[leaf])*.5);
                if(row===1 && data[p+515])col=bark;
                if(row>=2 && data[p+3])col=data[p+1]?bark:green.map(c=>c+(200-data[p])*.32);
            }
            const a=(128*row+y)*(3*W+1)+1+3*(144*i+x);
            buf.set(col,a);
        }
    }
    const be=n=>{const b=Buffer.alloc(4);b.writeUInt32BE(n);return b;};
    function chunk(tag,body){ const d=Buffer.concat([Buffer.from(tag),body]); return Buffer.concat([be(body.length),d,be(crc32(d))]); }
    const head=Buffer.concat([be(W),be(H),Buffer.from([8,2,0,0,0])]);
    fs.writeFileSync('figures/canopy.png',Buffer.concat([Buffer.from('89504e470d0a1a0a','hex'),
        chunk('IHDR',head),chunk('IDAT',deflateSync(buf)),chunk('IEND',Buffer.alloc(0))]));
}
