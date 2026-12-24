// From this directory: node analyze.mjs. No third-party libraries or network.
// Counterfactual flat prism masks, NOT a reconstruction of a particular frame.
import {readFileSync, writeFileSync} from "node:fs";
const csv = name => readFileSync("data/"+name+".csv","utf8").trim()
    .split(/\r?\n/).slice(1).map(l=>l.split(",").map(Number));
const mean = a=>a.reduce((x,y)=>x+y,0)/a.length;
const median = a=>{const b=[...a].sort((x,y)=>x-y);return (b[(b.length-1)>>1]+b[b.length>>1])/2};
function smooth(a,b,x) {
    const t=Math.max(0,Math.min(1,(x-a)/(b-a)));
    return t*t*(3-2*t);
}
const results=[];
for(let degrees=0;degrees<=90;degrees++){
    const theta=degrees*Math.PI/180, s=Math.sin(theta);
    const r=s/(s+Math.cos(theta)), tilt=smooth(.16,.62,s), pole=smooth(.80,.98,s);
    const low=1-tilt, middle=tilt-pole; // tilt and pole transitions are disjoint
    const lower=r*low+(1-r)*pole;
    const shared=lower+middle*Math.abs(.5-r);
    // Midpoint quadrature directly integrates the blended classifiers.
    const n=16384;
    let err=0, registered=0;
    for(let i=0;i<n;++i){
        const y=(i+.5)/n;
        const top=+(y<r);
        err+=Math.abs(top-(middle*+(y<.5)+pole));
        registered+=Math.abs(top-(middle*top+pole));
    }
    if(Math.abs(shared-err/n)>1/n || Math.abs(lower-registered/n)>1/n)
        throw Error("quadrature mismatch at "+degrees);
    results.push([degrees,r,shared,lower,0]);
}
writeFileSync("data/masks.csv","angle,roof,shared,registered,analytic\n"+
    results.map(row=>row.map(x=>+x.toFixed(7)).join(",")).join("\n")+"\n");
for(let j of [2,3]){
    const worst=results.reduce((a,b)=>a[j]>b[j]?a:b);
    console.log("mask",j,"mean",mean(results.map(r=>r[j])),"max",worst[j],"angle",worst[0]);
}
const tr=csv("flight"), shots=[15,605,941,1250,1640,2070,2420,2790];
const ranges=[[650,68],[980,160],[1300,360],[1700,1200],[2120,8500],[2480,22000],[Infinity,51000]];
let start=0;
for(const row of tr){
    const end=start+row[8]; // end exclusive; first presented frame numbered zero
    const bin=i=>ranges.find(([threshold])=>i<threshold)[1];
    row.push(start,end,bin(start),bin(end-1),+shots.some(i=>start<=i && i<end));
    start=end;
}
const included=tr.filter(r=>r[15]>=183 && r[17]===r[18] && !r[19]);
console.log("retained presentations",included.reduce((sum,r)=>sum+r[8],0),
            "retained windows with a frame over 25ms",included.filter(r=>r[3]>25).length);
console.log("presentations",start,"windows",tr.length,"selected",included.length,
            "worst",Math.max(...included.map(r=>r[3])),"peak sampled resident MiB",Math.max(...tr.map(r=>r[4])));
for(const [,alt] of ranges){
    const set=included.filter(r=>r[17]===alt);
    console.log("local z",alt,"n",set.length,"medians FPS / CPU scene / GPU scenery / GPU post",
        [1,5,13,14].map(i=>median(set.map(r=>r[i]))),"worst frame",Math.max(...set.map(r=>r[3])));
}
console.log("capture windows worst ms",tr.filter(r=>r[19]).map(r=>r[3]));
const samples=csv("cache"), [net,disk]=[2,3].map(i=>median(samples.map(a=>a[i])));
console.log("medians",net,disk,"ratio",net/disk,"paired median",median(samples.map(r=>r[2]/r[3])));
for(const z of [1.2,8.5,22,51])console.log("km",z,"tangent",Math.sqrt(z*(2*6371+z)));
console.log("MiB for packed and uniform layers",[235,459].map(n=>n*4*65535/2**20));
