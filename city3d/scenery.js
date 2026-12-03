import { roadPoints } from './atlas.js';
/* Fixed city geometry uses the same world units and lot footprints as the driver. */
import {MeshBuilder} from './engine.js';

const UP = 0.03;
const PALETTE = {
  homes: ['#e2b58f', '#d59473', '#e9c9a5', '#c98a70', '#d6b193', '#e6bc92', '#b7c4ae'],
  shops: ['#e7c9a3', '#cf987c', '#d7bc98', '#b2c4bd', '#ded0b4'],
  cornice: ['#f3dabc', '#e8c7a8', '#e0cfb7'],
  tiles: ['#ac5949', '#b5654d', '#92706a', '#ac6959', '#ad784f'],
  awnings: ['#397e76', '#a85843', '#4d8092', '#aa7741'],
  leaf: ['#6f9b66', '#829f5a', '#53866b', '#a2ad65', '#72a178'],
};
const at = (q, h) => [q[0],h,q[1]];
const between = (a,b,t) => [a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t];
const raised = (quad,h) => quad.map(p=>at(p,h));
const fullTurn = 2*Math.PI;
const length = (a,b) => Math.hypot(a[0]-b[0],a[1]-b[1]);
const select = (list,n) => list[n % list.length];

function randomSequence(seed) {
  let state = seed >>> 0;
  return () => {
    state = (Math.imul(state,1664525)+1013904223) >>> 0;
    return state/4294967296;
  };
}
function quadPoint(corners,u,v) {
  return between(between(corners[0],corners[1],u), between(corners[3],corners[2],u),v);
}
function inset(q,margin) {
  return [[margin,margin],[1-margin,margin],[1-margin,1-margin],[margin,1-margin]]
    .map(([u,v])=>quadPoint(q,u,v));
}
function orderQuad(q) {
  const area = q.reduce((s,a,i)=>{
    const b=q[(i+1)%4]; return s+a[0]*b[1]-a[1]*b[0];
  },0);
  return area<0 ? [q[1],q[0],q[3],q[2]] : q;
}
function floor(m,points,h,color) {
  m.quad(...raised(points,h).reverse(),color);
}
function footprint(m,q,base,top,color,roof=color) {
  for (let i=0;i<4;i++) {
    const a=q[i],b=q[(i+1)%4];
    m.quad(at(a,base),at(a,top),at(b,top),at(b,base),color);
  }
  floor(m,q,top,roof);
}
function strip(m,a,b,width,h,color) {
  const d=length(a,b);
  if (d<.001) return;
  const x=-(b[1]-a[1])*width/(2*d),z=(b[0]-a[0])*width/(2*d);
  floor(m,[[a[0]-x,a[1]-z],[b[0]-x,b[1]-z],[b[0]+x,b[1]+z],[a[0]+x,a[1]+z]],h,color);
}
function disk(m,x,z,height,radius,color,segments=12) {
  for(let i=0;i<segments;i++){
    const a=fullTurn*i/segments,b=fullTurn*(i+1)/segments;
    m.tri([x,height,z],[x+radius*Math.cos(b),height,z+radius*Math.sin(b)],
      [x+radius*Math.cos(a),height,z+radius*Math.sin(a)],color);
  }
}
function addRing(m,x,z,y,radius,height,color,n) {
  m.cylinder(x,y+height/2,z,radius,height,n,color);
}

// World-space coordinates along a street, positive side to its right in map coordinates.
function street(a,b) {
  const span=length(a,b),dx=(b[0]-a[0])/span,dz=(b[1]-a[1])/span;
  return {span,yaw:Math.atan2(dz,dx),p:(along,side=0)=>[a[0]+along*dx-side*dz,a[1]+along*dz+side*dx]};
}
function streetSurface(m,s,width,height,color) {
  floor(m,[s.p(0,-width/2),s.p(s.span,-width/2),s.p(s.span,width/2),s.p(0,width/2)],height,color);
}
function addRoads(m,scene) {
  const lit=new Set(scene.lights);
  const routes=scene.edges.map(([a,b])=>({a,b,...street(scene.nodes[a],scene.nodes[b])}));
  const bays=new Map((scene.bays || []).map(([a,b,side])=>[a+','+b,side]));
  // Surface layers interlock all arms of an intersection, even on the skew grid.
  for(const [width,h,color] of [[45,.002,'#9d9987'],[44,.012,'#c9c3aa'],[35.2,.022,'#e3dabf'],[34,UP,'#4c5961']]){
    for(const s of routes){
      streetSurface(m,s,width,h,color);
      const side=bays.get(s.a+','+s.b);
      if(side){
        const bend=[[11,-1],[16,5],[20,8],[28,8],[32,5],[37,0],[40,-1]];
        for(const end of [false,true]){
          for(let i=1;i<bend.length;i++){
            const [u,v]=bend[i-1],[w,t]=bend[i];
            const along = n=> end?s.span-n:n;
            floor(m,[s.p(along(u),side*(width/2-2)),s.p(along(w),side*(width/2-2)),
              s.p(along(w),side*(width/2+t)),s.p(along(u),side*(width/2+v))],h,color);
          }
        }
      }
    }
    for(const [x,z] of scene.nodes) disk(m,x,z,h,width/2,color,16);
  }
  for(const s of routes){
    // A pedestrian-scale lamp outside the sidewalk gives the moving camera a
    // nearby visual reference even along streets without a signal.
    if ((s.a+s.b)%3 !== 0) {
      const side = s.a%2 ? 1 : -1;
      const post=s.p(s.span*.31,23.8*side), neck=s.p(s.span*.31,21.6*side);
      addRing(m,post[0],post[1],.0,.37,10.2,'#546e6e',6);
      addRing(m,post[0],post[1],.0,.68,.95,'#7d8b82',6);
      const arm=street(post,neck);
      m.box((post[0]+neck[0])/2,10.2,(post[1]+neck[1])/2,arm.span,.32,.36,'#546e6e',arm.yaw);
      m.box(neck[0],10.12,neck[1],1.85,.48,.90,'#446267',s.yaw);
      m.box(neck[0],9.85,neck[1],1.38,.13,.69,'#f3dfac',s.yaw);
    }
    for(let u=28;u<s.span-24;u+=17){
      strip(m,s.p(u),s.p(Math.min(u+6,s.span-24)),.62,.11,'#c2be9b');
    }
    for(const end of [false,true]){
      if(!lit.has(end?s.b:s.a))continue;
      const p=(u,v)=>s.p(end?s.span-u:u,v);
      for(let v=-13.5;v<=13.5;v+=4.5) strip(m,p(16,v),p(20,v),1.85,.12,'#e4dfc7');
      strip(m,p(22,end?1:-15),p(22,end?15:-1),.7,.12,'#c9c9b8');
    }
  }
}

const headCache=new WeakMap();
export function signalHeads(scene) {
  if(headCache.has(scene))return headCache.get(scene);
  const result=[],lit=new Set(scene.lights);
  for(const [a,b] of scene.edges){
    for(const [node,other] of [[a,b],[b,a]]){
      if(!lit.has(node))continue;
      const s=street(scene.nodes[node],scene.nodes[other]);
      const [px,pz]=s.p(19,-18.25), [hx,hz]=s.p(19,-14.3);
      const nx=Math.cos(s.yaw),nz=Math.sin(s.yaw);
      result.push({node,horizontal:Math.abs(nx)>=Math.abs(nz),x:hx+nx*.51,
        y:12.25,z:hz+nz*.51,yaw:s.yaw,px,pz,hx,hz});
    }
  }
  headCache.set(scene,result);
  return result;
}
function poles(m,scene){
  for(const h of signalHeads(scene)){
    addRing(m,h.px,h.pz,.02,.55,13.2,'#526b6d',6);
    addRing(m,h.px,h.pz,.02,.9,1.3,'#657370',7);
    const arm=street([h.px,h.pz],[h.hx,h.hz]);
    m.box((h.px+h.hx)/2,13.25,(h.pz+h.hz)/2,arm.span,.48,.48,'#465a5a',arm.yaw);
    m.box(h.hx,h.y,h.hz,1,4,1.7,'#263438',h.yaw);
    m.box(h.hx,h.y+2.05,h.hz,1.4,.25,1.95,'#e6b85f',h.yaw);
  }
}
function crown(m,x,z,h,r,stretch,color,rng,n=7){
  const mid=[],upper=[],phase=rng()*fullTurn;
  for(let i=0;i<n;i++){
    const a=phase+i*fullTurn/n, b=a+.28, j=.86+.2*rng();
    mid.push([x+r*j*Math.cos(a),h+.09*r*stretch*rng(),z+r*j*Math.sin(a)]);
    upper.push([x+.65*r*Math.cos(b),h+.65*r*stretch,z+.65*r*Math.sin(b)]);
  }
  const top=[x,h+r*stretch,z],bottom=[x,h-.67*r*stretch,z];
  for(let i=0;i<n;i++){
    const next=(i+1)%n;
    m.tri(bottom,mid[i],mid[next],color);
    m.quad(mid[i],upper[i],upper[next],mid[next],color);
    m.tri(upper[i],top,upper[next],color);
  }
}
function tree(m,pos,r,rng,cypress=false){
  const [x,z]=pos;
  const trunk=cypress?r*1.1:r*1.35;
  addRing(m,x,z,0,Math.max(.5,r*.13),trunk+r*.4,'#85654e',5);
  const green=select(PALETTE.leaf,Math.floor(rng()*50));
  // Place the shadow below road markings and above the neighboring lot ground.
  disk(m,x+r*.58,z+r*.38,-.13,r*.98,'#8d9e79',8);
  crown(m,x,z,trunk+r*.55,r,cypress?2.05:1.05,green,rng,cypress?6:8);
}
function bench(m,position,angle){
  const [x,z]=position, nx=-Math.sin(angle),nz=Math.cos(angle);
  m.box(x,1.34,z,6.8,.42,1.95,'#ae7c55',angle);
  m.box(x+nx,2.15,z+nz,6.8,1.4,.24,'#ba8a5c',angle);
  for(const side of [-1,1]){
    m.box(x+side*2.3*Math.cos(angle),.64,z+side*2.3*Math.sin(angle),.36,1.3,1.6,'#51625d',angle);
  }
}
function blocks(m,scene){
  for(const lot of scene.lots){
    const q=lot.corners, p=(u,v)=>quadPoint(q,u,v);
    const rng=randomSequence(lot.variant);
    const land={park:'#99b87e',plaza:'#d7c6a7',downtown:'#ccbfa9',
      residential:'#b1ba91',industrial:'#acb2a5'}[lot.kind];
    floor(m,q,-.18,land);
    if(lot.kind==='park'){
      strip(m,p(.18,.74),p(.82,.29),4,-.08,'#ddccb0');
      strip(m,p(.46,.54),p(.26,.17),3,-.07,'#d7c7a8');
      for(let i=0;i<13;i++){
        const u=.18+rng()*.65,v=.17+rng()*.64;
        if(Math.abs(v-(.83-.68*u))>.075)tree(m,p(u,v),3.8+2.5*rng(),rng,i%5===0);
      }
      const pond=p(.65,.66);
      addRing(m,pond[0],pond[1],-.12,6.7,.34,'#a5aa85',10);
      addRing(m,pond[0],pond[1],.2,5.85,.12,'#65a9a5',10);
      bench(m,p(.42,.57),-.6);
    }else if(lot.kind==='plaza'){
      const center=p(.5,.5); const [x,z]=center;
      floor(m,inset(q,.19),-.08,'#d8c4a1');
      for(let t=.22;t<.8;t+=.1)strip(m,p(t,.2),p(t,.8),.32,-.04,'#bdae94');
      addRing(m,x,z,-.04,10,.8,'#c7b69b',12);
      addRing(m,x,z,.72,8.7,.25,'#68b3ad',12);
      addRing(m,x,z,.96,2.45,1.9,'#e6d3ae',10);
      addRing(m,x,z,2.8,4,.51,'#ccbea4',10);
      addRing(m,x,z,3.28,3.38,.22,'#84c5c0',10);
      addRing(m,x,z,3.47,.37,1.48,'#bee8df',6);
      bench(m,p(.35,.40),.25);bench(m,p(.64,.60),Math.PI+.25);
      for(const [u,v] of [[.24,.23],[.76,.23],[.24,.77],[.76,.77]])tree(m,p(u,v),4.4,rng,true);
    }else{
      for(const u of [.29,.72]){
        if(rng()<.85)tree(m,p(u,.15),3.2+1.9*rng(),rng,lot.kind==='industrial');
      }
    }
  }
}
function hull(points){
  const sorted=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
  const turn=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
  function side(seq){
    const out=[];
    for(const p of seq){
      while(out.length>1 && turn(out[out.length-2],out[out.length-1],p)<=0)out.pop();
      out.push(p);
    }
    return out.slice(0,-1);
  }
  return [...side(sorted),...side(sorted.reverse())];
}
function roofShadow(m,q,h,kind){
  const shape=hull([...q,...q.map(([x,z])=>[x+h*.57,z+h*.34])]);
  const shade={residential:'#919d82',downtown:'#acaa98',industrial:'#929b91',kiosk:'#a4a38e'}[kind];
  for(let i=1;i<shape.length-1;i++)m.tri(at(shape[0],-.102),at(shape[i+1],-.102),at(shape[i],-.102),shade);
}

function facade(m,a,b,h,kind,style,face,denseCity){
  const s=street(a,b),w=s.span;
  const loc=(u,height,out=.06)=>at(s.p(u,-out),height);
  function panel(l,r,base,top,color,out=.06){
    m.quad(loc(l,base,out),loc(l,top,out),loc(r,top,out),loc(r,base,out),color);
  }
  function band(base,top,out,color){
    panel(0,w,base,top,color,out);
  }
  const cream=select(PALETTE.cornice,style);
  const isShop=kind==='downtown'||kind==='kiosk';
  if(kind==='industrial'){
    const col='#738a89';
    if(face%2===0){
      const l=w*.3,r=w*.74;
      panel(l-.6,r+.6,0,h*.54+.65,'#766f62');
      panel(l,r,0,h*.54,'#829897',.13);
      for(let j=2;j<h*.54;j+=2)panel(l,r,j,j+.18,'#697b7b',.2);
    }
    const n=Math.max(2,Math.floor(w/5));
    for(let i=0;i<n;i++){
      const left=w*(i+.14)/n,right=w*(i+.83)/n;
      panel(left,right,h*.66,h*.86,col);
      panel(left+.35,right-.35,h*.69,h*.83,'#96b4b4',.11);
    }
    return;
  }
  const groundH=isShop?Math.min(8,h*.78):.8;
  const floors=Math.max(1,Math.round((h-groundH)/6.8));
  const bayWidth=(isShop?7.5:6.2)*(denseCity?1.12:1);
  const n=Math.max(1,Math.min(8,Math.round(w/bayWidth)));
  const cell=w/n;
  if(isShop){
    // Glazing is inset behind a continuous stone shopfront and striped canvas awning.
    panel(.65,w-.65,.7,groundH*.80,'#467177');
    for(let i=0;i<n;i++){
      const l=i*cell+.65,r=(i+1)*cell-.63;
      panel(l,r,1.15,groundH*.72,i%3?'#679394':'#4c797c',.12);
      panel(l,l+.34,1.2,groundH*.72,'#e2caaa',.19);
    }
    const accent=select(PALETTE.awnings,style+face);
    if(face%2===0||kind==='kiosk'){
      for(let i=0;i<n*2;i++){
        const l=.4+(w-.8)*i/(n*2),r=.4+(w-.8)*(i+1)/(n*2);
        const striped=i%2===0?accent:'#f0dcba';
        m.quad(loc(l,groundH*.86,.12),loc(r,groundH*.86,.12),
          loc(r,groundH*.68,1.55),loc(l,groundH*.68,1.55),striped);
        panel(l,r,groundH*.68-.43,groundH*.68,striped,1.55);
      }
    }
    band(groundH-.1,groundH+.38,.17,cream);
  }else if(face===0||face===2){
    band(.0,.6,.10,'#a9937d');
  }
  if(kind==='kiosk')return;
  for(let row=0;row<floors;row++){
    const base=groundH+row*(h-groundH)/floors;
    const top=groundH+(row+1)*(h-groundH)/floors;
    if(row>0 && isShop)band(base-.2,base+.15,.13,cream);
    for(let i=0;i<n;i++){
      const cx=(i+.5)*cell,hw=Math.min(isShop?2.22:1.56,cell*.27);
      const low=base+(top-base)*.24,high=base+(top-base)*.78;
      const door=!isShop && row===0 && i===Math.floor(n/2) && face===0;
      if(door){
        panel(cx-hw-.35,cx+hw+.35,.05,high+.2,cream,.10);
        panel(cx-hw,cx+hw,.05,high,'#446d64',.14);
        panel(cx-hw+.38,cx+hw-.38,high*.48,high-.45,'#779a95',.17);
        continue;
      }
      // In very dense cities the secondary elevations use a single pane.
      // Main façades retain their shutters, surrounds and balcony rails.
      if(denseCity && (face===1 || face===2)){
        panel(cx-hw,cx+hw,low,high,'#526e79',.15);
        continue;
      }
      panel(cx-hw-.29,cx+hw+.29,low-.32,high+.27,cream,.10);
      panel(cx-hw,cx+hw,low,high,(row+i+face)%3?'#486773':'#678992',.15);
      if(!isShop && w>15 && (style+i+face)%5===0){
        panel(cx-hw-.95,cx-hw-.35,low,high,'#5d8075',.15);
        panel(cx+hw+.35,cx+hw+.95,low,high,'#5d8075',.15);
      }else if(isShop){
        panel(cx-.10,cx+.10,low,high,'#a2b4af',.2);
      }
      panel(cx-hw-.35,cx+hw+.35,low-.35,low-.16,'#cabea5',.35);
      if (row>0 && n>=2 && !isShop && face%2===style%2 &&
          i===(style+face)%n && (style+row)%3!==0) {
        const width=Math.min(cell*.86,5.8);
        const mount=s.p(cx,-.85), rail=s.p(cx,-1.62);
        m.box(mount[0],low-.44,mount[1],width,.36,1.85,'#c2ab91',s.yaw);
        m.box(rail[0],low+.80,rail[1],width,.17,.17,'#426263',s.yaw);
        for (const fraction of [-.45,0,.45]) {
          const foot=s.p(cx+width*fraction,-1.62);
          m.box(foot[0],low+.13,foot[1],.14,1.4,.14,'#426263',s.yaw);
        }
      }
    }
  }
}
function ridgeRoof(m,q,h,rise,style){
  const roof=select(PALETTE.tiles,style);
  const [a,b,c,d]=q,near=at(between(a,b,.5),h+rise),far=at(between(d,c,.5),h+rise);
  m.tri(at(a,h),near,at(b,h),'#c4a286');
  m.tri(at(c,h),far,at(d,h),'#c4a286');
  m.quad(at(a,h),at(d,h),far,near,roof);
  m.quad(at(b,h),near,far,at(c,h),roof);
}
function building(m,record,damaged,denseCity){
  const q=orderQuad(record.corners),kind=record.kind,style=record.variant;
  const center=quadPoint(q,.5,.5);
  let h;
  if(kind==='residential')h=12.5+(style%3)*5.7;
  else if(kind==='downtown')h=23+(style%4)*5.5;
  else if(kind==='industrial')h=12+(style%3)*2.4;
  else h=8.5;
  if(damaged){
    roofShadow(m,q,2.0,kind);
    footprint(m,q,.0,1.3,'#a29485','#ad9e8e');
    const rng=randomSequence(style+703);
    for(let i=0;i<12;i++){
      const [x,z]=quadPoint(q,.14+.72*rng(),.14+.72*rng());
      const r=.7+rng()*1.9;
      m.box(x,1.3+r*.55,z,r*1.45,r*1.1,r,select(['#927d6b','#baa38d','#918e82'],i),rng()*3);
    }
    return;
  }
  roofShadow(m,q,h,kind);
  const wall=kind==='residential'?select(PALETTE.homes,style):kind==='industrial'?
    select(['#b3c1b8','#a4bab9','#c4b495'],style):select(PALETTE.shops,style);
  footprint(m,q,-.16,h,wall,'#c5b29b');
  for(let f=0;f<4;f++)facade(m,q[f],q[(f+1)%4],h,kind,style,f,denseCity);
  if(kind==='residential'){
    const eave=inset(q,-.015);
    footprint(m,eave,h-.26,h+.15,'#74655c');
    ridgeRoof(m,eave,h+.15,2.7+style%3,style);
    if(style%3!==0){
      const [x,z]=quadPoint(q,.71,.35);
      m.box(x,h+3.7,z,1.9,4,1.6,'#ab7869');
      m.box(x,h+5.7,z,2.2,.46,1.95,'#756a61');
    }
  }else{
    footprint(m,inset(q,-.008),h,h+.72,kind==='industrial'?'#8c9b99':'#eee1c8','#a39d89');
    const terrace=inset(q,.045);
    floor(m,terrace,h+.74,kind==='industrial'?'#9ca6a3':'#baaf9c');
    if(kind==='downtown' && style%3!==0){
      const crown=inset(q,.20);
      footprint(m,crown,h+.75,h+3.4,'#dac8b0','#c2b29e');
      const ac=quadPoint(q,.50,.54);
      m.box(ac[0],h+4,ac[1],3.3,.96,2.4,'#9ca7a0');
    }
    if(kind==='industrial'){
      for(const u of [.28,.65]){
        const p=quadPoint(q,u,.50);
        addRing(m,p[0],p[1],h+.75,1.43,1.4,'#809594',8);
        addRing(m,p[0],p[1],h+2.1,1.52,.40,'#b9c4b9',8);
      }
    }
    if(kind==='kiosk'){
      const awning=select(PALETTE.awnings,style);
      m.box(center[0],h+1.28,center[1],3.4,1.12,1.4,awning);
    }
  }
}

function backdrop(m,scene){
  const [x0,z0,x1,z1]=scene.bounds,cx=(x0+x1)/2,cz=(z0+z1)/2;
  const span=Math.max(x1-x0,z1-z0), rng=randomSequence(20137);
  const radius=span*.67+760;
  floor(m,[[cx-3500,cz-3500],[cx+3500,cz-3500],[cx+3500,cz+3500],[cx-3500,cz+3500]],-.7,'#9db38a');
  // Two folded hillside ridges form a continuous skyline at street level.
  for(let layer=0;layer<2;layer++){
    const ring=[];
    const nr=43, rad=radius+layer*400;
    for(let i=0;i<nr;i++){
      const ang=i*fullTurn/nr;
      const hill=120+layer*115+Math.sin(ang*5+layer)*40+rng()*85;
      ring.push({p:[cx+Math.cos(ang)*rad,hill,cz+Math.sin(ang)*rad],
        base:[cx+Math.cos(ang)*(rad-420),-.9,cz+Math.sin(ang)*(rad-420)]});
    }
    for(let i=0;i<nr;i++){
      const a=ring[i],b=ring[(i+1)%nr];
      const face=layer?['#93a8ae','#99adb1','#a0b4b8']:['#829d90','#8da398','#94a998'];
      m.quad(a.base,a.p,b.p,b.base,face[(i*7+layer)%3]);
    }
  }
  for(let i=0;i<94;i++){
    let x=x0-180+rng()*(x1-x0+360),z=z0-180+rng()*(z1-z0+360);
    if(x>x0-30&&x<x1+30&&z>z0-30&&z<z1+30)continue;
    tree(m,[x,z],3.9+rng()*3.0,rng,i%3!==0);
  }
}

function realRoads(m,scene) {
  const lit=new Set(scene.lights), ends=new Map(), lines=[];
  for(const road of scene.real.roads) {
    const points=roadPoints(road,scene);
    if(points.length<2)continue;
    const spans=[];
    for(let i=1;i<points.length;i++){
      if(length(points[i-1],points[i])>.005)spans.push(street(points[i-1],points[i]));
    }
    for(const p of points)ends.set(p.join(','),p);
    lines.push({road,spans});
  }
  for(const [width,h,color] of [[44,.012,'#cbbfa8'],[35.2,.022,'#e4d9c0'],[34,.030,'#525c60']]){
    for(const {spans} of lines)for(const span of spans)streetSurface(m,span,width,h,color);
    for(const [x,z] of ends.values()) disk(m,x,z,h,width/2,color,12);
  }
  for(const {road,spans} of lines){
    let lengthSoFar=0;
    const total=spans.reduce((acc,s)=>acc+s.span,0);
    for(const span of spans){
      const low=Math.max(lengthSoFar,24),high=Math.min(lengthSoFar+span.span,total-24);
      for(let u=Math.ceil(low/18)*18;u<high;u+=18){
        strip(m,span.p(u-lengthSoFar),span.p(Math.min(u+6,high)-lengthSoFar),.7,.12,'#ddd2b6');
      }
      lengthSoFar+=span.span;
    }
    for(const [node,s,back] of [[road.a,spans[0],false],[road.b,spans.at(-1),true]]){
      if(!s || !lit.has(node) || s.span<24)continue;
      const p=(u,d)=>s.p(back?s.span-u:u,d);
      for(let d=-13;d<=13;d+=4)strip(m,p(17,d),p(20,d),1.6,.13,'#ece6d6');
      strip(m,p(22,back?1:-15),p(22,back?15:-1),.7,.13,'#ded6c3');
    }
  }
}

function signedCross(a,b,c) {return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);}

function realBuildings(mesh,scene) {
  const buildings=scene.real.buildings||[];
  const nearby=[];
  for(const route of Object.values(scene.driveRoutes||{initial:scene.driveRoute||[]})){
    for(let i=0;i<route.length;i+=9)nearby.push(route[i]);
  }
  // Ear clipping preserves concave courtyards open to a street. Display source
  // rings at their actual points; use a uniform illustrative height if absent.
  for(const [i,b] of buildings.entries()){
    const ring=[];
    for(const p of b.points||[])if(!ring.length||length(ring.at(-1),p)>.05)ring.push(p);
    if(ring.length>2 && length(ring.at(-1),ring[0])<.05)ring.pop();
    if(ring.length<3)continue;
    const twiceArea=ring.reduce((n,p,j)=>{const q=ring[(j+1)%ring.length];return n+p[0]*q[1]-p[1]*q[0];},0);
    if(twiceArea<0)ring.reverse();
    const canopy = b.kind==='roof';
    const levelsMetres = Number.isFinite(b.levels) && b.levels>0 ? b.levels*3 : canopy ? 3.4 : 8;
    const h=3*(Number.isFinite(b.heightM)&&b.heightM>0 ? b.heightM : levelsMetres);
    const x=ring.map(p=>p[0]),z=ring.map(p=>p[1]);
    const x0=Math.min(...x)-130,x1=Math.max(...x)+130,z0=Math.min(...z)-130,z1=Math.max(...z)+130;
    const near=nearby.some(([,x,z])=>x>x0&&x<x1&&z>z0&&z<z1);

    const color=['#c4a78f','#c6b4a2','#d1b79a','#c6aa98'][i%4];
    for(let j=0;j<ring.length;j++){
      const a=ring[j],z=ring[(j+1)%ring.length];
      mesh.quad(at(a,canopy?h-.45:0),at(a,h),at(z,h),at(z,canopy?h-.45:0),color);
      if(canopy) {
        if(j%2===0) mesh.box(a[0],h/2,a[1],.22,h,.22,'#777b72',0);
        continue;
      }
      if(!near)continue;
      const side=street(a,z);
      // Windows follow actual façade direction, not a rectangular replacement.
      for(let along=4;along<side.span-2;along+=9)
        for(let y=4;y<h-2;y+=8) {
          const u=side.p(along,-.04),v=side.p(Math.min(along+2.7,side.span-.5),-.04);
          mesh.quad(at(u,y),at(u,y+2.8),at(v,y+2.8),at(v,y),'#7f8984');
        }
    }
    const remaining=ring.slice();
    while(remaining.length>2) {
      let ear=false;
      for(let j=0;j<remaining.length;j++){
        const a=remaining[(j+remaining.length-1)%remaining.length], b=remaining[j], c=remaining[(j+1)%remaining.length];
        if(Math.abs(signedCross(a,b,c))<1e-6){remaining.splice(j,1);ear=true;break;}
        if(signedCross(a,b,c)<0)continue;
        if(remaining.some(p=>p!==a&&p!==b&&p!==c && signedCross(a,b,p)>=0&&signedCross(b,c,p)>=0&&signedCross(c,a,p)>=0))continue;
        mesh.tri(at(a,h),at(c,h),at(b,h),'#b8b2a2');
        remaining.splice(j,1);ear=true;break;
      }
      if(!ear)break;
    }
  }
}

export function buildScenery(scene,damagedRoofIds=new Set()){
  const mesh=new MeshBuilder();
  if(scene.real) {
    const [x0,z0,x1,z1]=scene.bounds;
    floor(mesh,[[x0-2200,z0-2200],[x1+2200,z0-2200],[x1+2200,z1+2200],[x0-2200,z1+2200]],-.3,'#c3c0a7');
    realBuildings(mesh,scene);
    realRoads(mesh,scene);
    poles(mesh,scene);
    for(const crossing of scene.crossings||[]){
      if(crossing.kind!=='pedestrian'||!crossing.point||!crossing.axis)continue;
      const [x,z]=crossing.point,[u,v]=crossing.axis,s=street([x,z],[x+u,z+v]);
      for(let d=-13;d<=13;d+=4)strip(mesh,s.p(-2,d),s.p(2,d),1.7,.13,'#ece6d6');
    }
    return mesh;
  }
  backdrop(mesh,scene);
  blocks(mesh,scene);
  const denseCity=scene.roofs.length>128;
  for(const r of scene.roofs)building(mesh,r,damagedRoofIds.has(r.id),denseCity);
  addRoads(mesh,scene);
  if (scene.crossing) {
    const {point, axis} = scene.crossing;
    const crossing = street(point, [point[0] + axis[0], point[1] + axis[1]]);
    for (let side = -14; side <= 14; side += 4) {
      strip(mesh, crossing.p(-3, side), crossing.p(3, side), 2, .15, '#e9e4d3');
    }
  }
  poles(mesh,scene);
  return mesh;
}
