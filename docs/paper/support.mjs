// Camera looks at the box centre. All lengths in metres, all arithmetic binary64.
// Independent slab intersection vs a reimplementation of scenery.vert. No GPU timings.
import fs from 'node:fs';
import assert from 'node:assert/strict';
const dim=Number(process.argv[2]||128);
assert(Number.isInteger(dim)&&dim>0);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const ease=x=>{x=Math.max(0,Math.min(1,x));return x*x*(3-2*x)};
const results=[];
for(const X of [10,40,120])for(const multiple of [2.1,4,10])
for(let az=0;az<=90;az+=5)for(const el of [2,10,30,60,85]){
    const s=[X,8,6],a=az*Math.PI/180,e=el*Math.PI/180;
    const eye=[Math.sin(a)*Math.cos(e),-Math.cos(a)*Math.cos(e),Math.sin(e)];
    const right=[Math.cos(a),Math.sin(a),0],up=[-Math.sin(a)*Math.sin(e),Math.cos(a)*Math.sin(e),Math.cos(e)];
    const sup=n=>dot(s,n.map(Math.abs));
    const radius=Math.hypot(...s),R=multiple*radius,F=sup(eye),w=sup(right),h=sup(up);
    const k=R/Math.max(R-F,.25*R),x=right[0];
    const limit=Math.max(0,Math.min(1,(radius-F)/Math.max(2*Math.abs(right[1])*s[1],1e-5)));
    const tilt=Math.max(-limit,Math.min(limit,-eye[0]*x/Math.max(x*x,1e-6)))*ease((Math.abs(x)*X/w-.5)/.3);
    const S=sup(eye.map((v,i)=>v+tilt*right[i]));
    const b=Math.min(6,Math.max(.05*X,Math.min(.25*Math.min(w,h),2)));
    assert(R-S-b>.25*R);
    let hits=0,miss=0,behind=0,guard=0,maxDeficit=0;
    const lead=[0,0,0],over=[0,0,0];
    for(let i=0;i<dim;i++)for(let j=0;j<dim;j++){
        const u=(2*(i+.5)/dim-1)*w*k,v=(2*(j+.5)/dim-1)*h*k;
        let lo=0,hi=Infinity;
        for(let l=0;l<3;l++){
            const start=R*eye[l],d=u*right[l]+v*up[l]-start;
            if(Math.abs(d)<1e-12){ if(Math.abs(start)>s[l])hi=-1; continue; }
            const p=(-s[l]-start)/d,q=(s[l]-start)/d;
            lo=Math.max(lo,Math.min(p,q));hi=Math.min(hi,Math.max(p,q));
        }
        if(lo>hi)continue;
        hits++;
        if(Math.abs(u)>w || Math.abs(v)>h)miss++;
        if(lo<1-1e-10)behind++;
        const depths=[R-F,R*(R-S)/(R-tilt*u),R*(R-S-b)/(R-tilt*u)];
        for(let m=0;m<3;m++){
            const advance=R*lo-depths[m];
            lead[m]+=advance;
            if(advance>5) over[m]++;
            if(advance< -1e-7) guard++;
            maxDeficit=Math.max(maxDeficit,-advance);
        }
    }
    assert(hits>0 && guard===0);
    results.push([X,multiple,az,el,hits,miss/hits,behind/hits,k*k,tilt,
        ...lead.map(v=>v/hits),...over.map(v=>v/hits),maxDeficit]);
}
const head='halfX,rangeRadii,az,el,hits,crop,behind,area,tilt,front,tilted,relief,overFront,overTilt,overRelief,maxDeficit';
console.log('grid, poses, rays, hits, worst deficit (m)',dim,results.length,results.length*dim*dim,
    results.reduce((s,r)=>s+r[4],0),Math.max(...results.map(r=>r[15])));
console.log(head);
for(const category of [0,1])for(const k of new Set(results.map(r=>r[category]))){
    const sel=results.filter(r=>r[category]===k);
    const avg=i=>sel.reduce((a,r)=>a+r[i],0)/sel.length;
    console.log(category,k,[5,6,7,9,10,11,12,13,14].map(i=>avg(i).toFixed(5)).join(' '),
        'tilt reduces/equal/increases',...[-1,0,1].map(j=>sel.filter(r=>Math.sign(Math.round((r[10]-r[9])*1e6))===j).length));
}
if(dim===128){
    fs.writeFileSync('data/support.csv',[head,...results.map(r=>r.join(','))].join('\n')+'\n');
    fs.writeFileSync('data/aspect.csv',[head,...results.filter(r=>r[0]===120&&r[1]===4&&r[3]===10).map(r=>r.join(','))].join('\n')+'\n');
}
