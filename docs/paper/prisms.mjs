// Independent orthographic check of the proxy in normalized coordinates.
// No shader, texture or measured pixels enter this comparison.
import {writeFileSync} from "node:fs";
const dot=(u,v)=>u[0]*v[0]+u[1]*v[1]+u[2]*v[2];
const cross=(u,v)=>[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
const sub=(u,v)=>u.map((e,i)=>e-v[i]);
const triangles=[];
for(let axis=0;axis<3;++axis)for(const sign of [-1,1]){
    const corner=(s,t)=>{const a=[];a[axis]=sign;a[(axis+1)%3]=s;a[(axis+2)%3]=t;return a};
    const a=corner(-1,-1), b=corner(1,-1), c=corner(1,1), d=corner(-1,1);
    for(const [p,q] of [[b,c],[c,d]])
        triangles.push({a,ab:sub(p,a),ac:sub(q,a),roof:+(axis===2 && sign>0)});
}
// Unculled ray-triangle intersections, take nearest. Miss = -1.
function mesh(origin,prepared){
    let label=-1, t=Infinity;
    for(const {a,ab,ac,roof,h,inverse,dir} of prepared){
        const s=sub(origin,a),u=inverse*dot(s,h);
        if(u<0 || u>1)continue;
        const q=cross(s,ab),v=inverse*dot(dir,q);
        if(v<0 || u+v>1)continue;
        const hit=inverse*dot(ac,q);
        if(hit<t && hit>0){t=hit;label=roof;}
    }
    return label;
}
function slab(origin,dir){
    let lo=-Infinity,hi=Infinity,id=-1;
    for(let i=0;i<3;i++){
        const inv=(dir[i]<0?-1:1)/Math.max(Math.abs(dir[i]),1e-5);
        const mid=-origin[i]*inv,span=Math.abs(inv);
        if(mid-span>=lo){lo=mid-span;id=i;}
        hi=Math.min(hi,mid+span);
    }
    return lo>hi?-1:+(id===2 && dir[2]<0);
}
const rows=[],N=128;
for(let az=0;az<=45;az+=7.5)for(let el=5;el<90;el+=10){
    const phi=az*Math.PI/180,t=el*Math.PI/180;
    const right=[Math.cos(phi),Math.sin(phi),0];
    const eye=[Math.sin(phi)*Math.cos(t),-Math.cos(phi)*Math.cos(t),Math.sin(t)];
    const dir=eye.map(x=>-x),up=cross(eye,right);
    const prepared=triangles.map(tr=>{
        const h=cross(dir,tr.ac);
        return {...tr,h,inverse:1/dot(tr.ab,h),dir};
    }).filter(tr=>Number.isFinite(tr.inverse));
    let inside=0,tops=0,errors=0;
    for(let i=0;i<N;i++)for(let j=0;j<N;j++){
        // Square of side 3.6 contains the whole projection of [-1,1]^3.
        const x=3.6*((i+.5)/N-.5),y=3.6*((j+.5)/N-.5);
        const origin=eye.map((v,k)=>3*v+x*right[k]+y*up[k]);
        const label=mesh(origin,prepared);
        if(label>=0){inside++;tops+=label;}
        if(label!==slab(origin,dir))errors++;
    }
    const projected=eye[2]/eye.reduce((s,v)=>s+Math.abs(v),0);
    rows.push([az,el,N*N,inside,tops,errors,projected,Math.abs(projected-tops/inside)]);
}
const sum=i=>rows.reduce((s,r)=>s+r[i],0);
console.log('prisms: rays, hits, mismatches, worst absolute roof fraction difference',
   sum(2),sum(3),sum(5),Math.max(...rows.map(r=>r[7])));
writeFileSync("data/prisms.csv","azimuth,elevation,rays,hits,roof,mismatches,expected,absolute_error\n"+
    rows.map(row=>row.join(",")).join("\n")+"\n");
if(sum(5))throw Error("slab vs mesh mismatch");
