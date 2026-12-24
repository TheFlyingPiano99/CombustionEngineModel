// Continuous image-area integration on the visible faces of a centred box.
// Projected areas, first moments and reciprocal depths are exact up to roundoff.
// This is an article-only baseline. It does NOT modify the renderer.
import fs from 'node:fs';
import assert from 'node:assert/strict';
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const input=fs.readFileSync('data/support.csv','utf8').trim().split(/\r?\n/).slice(1);
const result=[];
for(const line of input){
    const [X,m,az,el,hits,,,,tilt]=line.split(',').map(Number);
    const s=[X,8,6],a=az*Math.PI/180,e=el*Math.PI/180;
    const f=[Math.sin(a)*Math.cos(e),-Math.cos(a)*Math.cos(e),Math.sin(e)];
    const r=[Math.cos(a),Math.sin(a),0],u=[-Math.sin(a)*Math.sin(e),Math.cos(a)*Math.sin(e),Math.cos(e)];
    const H=n=>dot(s,n.map(Math.abs)),rho=Math.hypot(...s),R=m*rho;
    const F=H(f),w=H(r),h=H(u),k=R/(R-F);
    const l=Math.max(0,Math.min(1,(rho-F)/Math.max(2*Math.abs(r[1])*s[1],1e-5)));
    const corners=Array.from({length:8},(_,mask)=>s.map((v,i)=>mask&(1<<i)?v:-v));
    const pixels=corners.map(v=>{
        const q=R/(R-dot(v,f));
        return [q*dot(v,r),q*dot(v,u),q];
    });
    let area=0,mu=0,qbar=0;
    const visible=new Set();
    function triangle(i,j,k){
        const [p,q,t]=[pixels[i],pixels[j],pixels[k]];
        const A=Math.abs((q[0]-p[0])*(t[1]-p[1])-(q[1]-p[1])*(t[0]-p[0]))/2;
        area+=A;
        mu+=A*(p[0]+q[0]+t[0])/3;
        qbar+=A*(p[2]+q[2]+t[2])/3;
        visible.add(i);visible.add(j);visible.add(k);
    }
    for(let i=0;i<3;i++){
        if(Math.abs(R*f[i])<=s[i])continue;
        const base=f[i]>0?1<<i:0,b=1<<((i+1)%3),c=1<<((i+2)%3);
        triangle(base,base|b,base|b|c);
        triangle(base,base|b|c,base|c);
    }
    assert(area>0);
    mu/=area;qbar/=area;
    const check=area/(4*w*h*k*k)-hits/(128*128);
    for(const b of [0,Math.min(6,Math.max(.05*X,Math.min(.25*Math.min(w,h),2)))]){
        // Keep the entire expanded quad in front and the denominator unclamped.
        let hi=Math.min(l,.99*R/(k*w)),lo=-hi;
        for(const v of corners){
            const d=dot(v,r),c=.75*R-b-dot(v,f);
            assert(c>=0);
            if(d>0)hi=Math.min(hi,c/d);
            if(d<0)lo=Math.max(lo,c/d);
        }
        assert(tilt>=lo-1e-12 && tilt<=hi+1e-12);
        const denom=t=>R-b-H(f.map((x,i)=>x+t*r[i]));
        const bias=t=>100*((R-t*mu)/(denom(t)*qbar)-1);
        const candidates=[0,lo,hi];
        for(let i=0;i<3;i++)if(Math.abs(r[i])>1e-12){
            const t=-f[i]/r[i];
            if(t>lo && t<hi)candidates.push(t);
        }
        const opt=candidates.reduce((a,b)=>bias(b)<bias(a)?b:a);
        assert(bias(opt)>-1e-9 && bias(opt)<=bias(tilt)+1e-9);
        for(const i of visible){
            const [x,,q]=pixels[i];
            assert((R-opt*x)/denom(opt)>=q-1e-10);
        }
        // Cross-check enumeration against a dense grid without using the derivative.
        let grid=Infinity;
        for(let i=0;i<=1024;i++)grid=Math.min(grid,bias(lo+(hi-lo)*i/1024));
        assert(grid>=bias(opt)-1e-9);
        result.push([X,m,az,el,b,mu,qbar,tilt,opt,bias(0),bias(tilt),bias(opt),grid-bias(opt),Math.abs(check)]);
    }
}
const header='halfX,rangeRadii,az,el,b,centroid,meanReciprocal,heuristic,optimal,frontPct,heuristicPct,optimalPct,gridExcess,areaGap';
assert.equal(result.length,1710);
for(const relief of [false,true])for(const x of [10,40,120,0]){
    const sample=result.filter(r=>!!r[4]===relief&&(!x||r[0]===x));
    const avg=i=>sample.reduce((s,r)=>s+r[i],0)/sample.length;
    const max=i=>Math.max(...sample.map(r=>r[i]));
    console.log(relief?'ground':'zero',x,'N',sample.length,'mean %',...[9,10,11].map(avg),'improve',sample.filter(r=>r[10]-r[11]>1e-7).length,'max grid excess & area gap',max(12),max(13));
}
fs.writeFileSync('data/planes.csv',[header,...result.map(r=>r.join(','))].join('\n')+'\n');
