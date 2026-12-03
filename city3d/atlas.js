/* Offline street atlas: map geometry is in local east/south coordinates. */
const FONT = '"DejaVu Sans","Noto Sans Armenian",sans-serif';
const cache = new WeakMap();

export function routeForFrame(scene, frame) {
    return scene.driveRoutes?.[frame.routeVersion ?? 0] ?? scene.driveRoute;
}

export function roadPoints(road, scene) {
    return road.points ?? road.geometry ?? [scene.nodes[road.a], scene.nodes[road.b]];
}

function line(ctx, points, project) {
    points.forEach((point, i) => {
        const [x, y] = project(point);
        if (i === 0) ctx.moveTo(x,y); else ctx.lineTo(x,y);
    });
}

function drawBase(scene, width, height, ratio, extent) {
    const bg = document.createElement('canvas');
    bg.width = Math.round(width*ratio); bg.height = Math.round(height*ratio);
    const ctx = bg.getContext('2d');
    ctx.scale(ratio,ratio);
    let [x0,z0,x1,z1] = scene.bounds;
    if(extent && scene.driveRoute?.length){
        // Include the initial and replanned paths; a weather or time switch
        // can then be inspected without changing the map registration.
        x0=z0=Infinity; x1=z1=-Infinity;
        for(const route of Object.values(scene.driveRoutes||{initial:scene.driveRoute})){
            for(const [,x,z] of route){ x0=Math.min(x,x0);z0=Math.min(z,z0);x1=Math.max(x,x1);z1=Math.max(z,z1); }
        }
        const pad=Math.max(35,.08*Math.max(x1-x0,z1-z0));
        x0-=pad;z0-=pad;x1+=pad;z1+=pad;
    }
    const margin = width < 575 ? 13 : 30;
    const top = 64, bottom = width < 575 ? 89 : 64;
    const scale = Math.max(.001,Math.min((width-2*margin)/(x1-x0 || 1),(height-top-bottom)/(z1-z0 || 1)));
    const cx = width/2, cy = (height-bottom+top)/2;
    const project = ([x,z]) => [cx + (x-(x0+x1)/2)*scale,cy + (z-(z0+z1)/2)*scale];
    ctx.fillStyle = '#f1eee4'; ctx.fillRect(0,0,width,height);
    // Faint coordinate grid at a fixed metric spacing, independent of zoom.
    const stepM = scale*3*100 > 130 ? 50 : scale*3*100 < 24 ? 200 : 100;
    const step = scale*3*stepM;
    ctx.lineWidth=.6; ctx.strokeStyle='#e2dfd2';ctx.beginPath();
    const [zeroX,zeroY]=project([0,0]);
    for(let x=(zeroX % step+step)%step;x<width;x+=step){ctx.moveTo(x,0);ctx.lineTo(x,height);}
    for(let y=(zeroY % step+step)%step;y<height;y+=step){ctx.moveTo(0,y);ctx.lineTo(width,y);}
    ctx.stroke();
    ctx.lineJoin='round';ctx.lineCap='round';
    ctx.strokeStyle='#b9b3a2';ctx.lineWidth=.55;
    for(const [i,b] of (scene.real.buildings||[]).entries()) {
        if (!b.points?.length) continue;
        ctx.beginPath(); line(ctx,b.points,project);ctx.closePath();
        ctx.fillStyle=['#cecabd','#d5cdbd','#d2c7b6','#c5c5b6'][i%4];
        ctx.fill();ctx.stroke();
    }
    const roads=scene.real.roads || [];
    const roadWidth=Math.max(3, Math.min(16,scale*33));
    ctx.beginPath();
    for(const road of roads)line(ctx,roadPoints(road,scene),project);
    ctx.strokeStyle='#b1ad9a';ctx.lineWidth=roadWidth+2.6;ctx.stroke();
    ctx.strokeStyle='#fffdf6';ctx.lineWidth=roadWidth;ctx.stroke();
    // Street IDs and short pieces often repeat the same name. Label the longest
    // visible stroke per name, reserve its rotated bounds, and skip collisions.
    const candidates=[];
    for(const road of roads){
        if(!road.name)continue;
        const p=roadPoints(road,scene), coords=p.map(project);
        for(let i=1;i<coords.length;i++) {
            const a=coords[i-1], b=coords[i], dx=b[0]-a[0],dy=b[1]-a[1];
            candidates.push({name:road.name,x:(a[0]+b[0])/2,y:(a[1]+b[1])/2,
                len:Math.hypot(dx,dy),angle:Math.atan2(dy,dx)});
        }
    }
    const labels=[],used=new Set();
    candidates.sort((a,b)=>b.len-a.len);
    ctx.font='500 '+(width<575?9:11)+'px '+FONT;
    for(const {name,x,y,len,angle} of candidates) {
        if(used.has(name))continue;
        const w=ctx.measureText(name).width, h=13;
        if(len<Math.min(w*.48,25))continue;
        const rot=angle>Math.PI/2?angle-Math.PI:angle < -Math.PI/2?angle+Math.PI:angle;
        const halfX=(Math.abs(Math.cos(rot))*w+Math.abs(Math.sin(rot))*h)/2+5;
        const halfY=(Math.abs(Math.sin(rot))*w+Math.abs(Math.cos(rot))*h)/2+4;
        if(x-halfX<margin/2||x+halfX>width-margin/2||y-halfY<top-8||y+halfY>height-bottom+16)continue;
        if(labels.some(a=>Math.abs(x-a.x)<halfX+a.halfX && Math.abs(y-a.y)<halfY+a.halfY))continue;
        labels.push({x,y,rot,halfX,halfY,name});used.add(name);
    }
    const labelLayer = document.createElement('canvas');
    labelLayer.width=bg.width;labelLayer.height=bg.height;
    const labelCtx=labelLayer.getContext('2d');labelCtx.scale(ratio,ratio);
    labelCtx.font=ctx.font;labelCtx.lineJoin='round';labelCtx.textAlign='center';labelCtx.textBaseline='middle';
    for (const label of labels) {
        labelCtx.save();labelCtx.translate(label.x,label.y);labelCtx.rotate(label.rot);
        labelCtx.strokeStyle='#fffdf5';labelCtx.lineWidth=3.5;labelCtx.strokeText(label.name,0,0);
        labelCtx.fillStyle='#55584b';labelCtx.fillText(label.name,0,0);labelCtx.restore();
    }
    return {bg,labelLayer,width,height,ratio,project,scale,extent};
}

function pin(ctx,p,text,color,offset) {
    const x=p[0], y=p[1]+offset;
    ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(p[0],p[1]);ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.stroke();
    ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
    ctx.lineWidth=1.5;ctx.strokeStyle='#fffdf6';ctx.stroke();
    ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillStyle='white';ctx.font='bold 10px '+FONT;ctx.fillText(text,x,y+.5);
}

export function paintAtlas(canvas,scene,frame,extent=false) {
    const width=canvas.clientWidth,height=canvas.clientHeight;
    if(width<10 || height<10)return;
    const ratio=Math.min(2,window.devicePixelRatio||1);
    let base=cache.get(scene);
    if(!base || base.width!==width || base.height!==height || base.ratio!==ratio || base.extent!==extent) {
        canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);
        base=drawBase(scene,width,height,ratio,extent);cache.set(scene,base);
    }
    const ctx=canvas.getContext('2d'), project=base.project;
    ctx.setTransform(ratio,0,0,ratio,0,0);
    ctx.drawImage(base.bg,0,0,width,height);
    const route=routeForFrame(scene,frame);
    ctx.lineCap='round';ctx.lineJoin='round';
    if (route?.length) {
        const active=frame.routeVersion>0;
        if(active && scene.driveRoute) {
            ctx.beginPath();line(ctx,scene.driveRoute.map(p=>p.slice(1)),project);
            ctx.setLineDash([4,4]);ctx.strokeStyle='#aa8870';ctx.lineWidth=2;ctx.stroke();ctx.setLineDash([]);
        }
        const drawable=frame.state==='no_route'?route.filter(([station])=>station<=frame.stationM):route;
        ctx.beginPath();line(ctx,drawable.map(p=>p.slice(1)),project);
        ctx.lineWidth=width<575?5:6;ctx.strokeStyle='#fffef4';ctx.stroke();
        ctx.lineWidth=width<575?2.8:3.8;ctx.strokeStyle=active?'#be611e':'#077767';ctx.stroke();
    }
    ctx.drawImage(base.labelLayer,0,0,width,height);
    for(const id of scene.lights) {
        const [x,y]=project(scene.nodes[id]);ctx.beginPath();ctx.arc(x,y,2.2,0,2*Math.PI);
        ctx.fillStyle='#514a3c';ctx.fill();ctx.strokeStyle='#fffce8';ctx.lineWidth=.8;ctx.stroke();
    }
    for (const edge of frame.blocked) {
        const a=scene.nodes[edge.a],b=scene.nodes[edge.b];
        const [x,y]=project(edge.point??[(a[0]+b[0])/2,(a[1]+b[1])/2]);
        ctx.fillStyle='#a83a2e';ctx.fillRect(x-6,y-6,12,12);
        ctx.strokeStyle='white';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x-3,y);ctx.lineTo(x+3,y);ctx.stroke();
    }
    function car(item,ego) {
        const [x,y]=project([item.x,item.z]);
        ctx.save();ctx.translate(x,y);ctx.rotate(item.heading);
        const size=ego?6.8:4;
        ctx.beginPath();ctx.moveTo(size*1.38,0);ctx.lineTo(-size,size*.70);ctx.lineTo(-size*.57,0);ctx.lineTo(-size,-size*.70);ctx.closePath();
        ctx.fillStyle=ego?'#05483e':'#52627a';ctx.fill();ctx.strokeStyle='#ffffff';ctx.lineWidth=ego?1.4:.8;ctx.stroke();ctx.restore();
    }
    for(const actor of frame.actors) {
        if(actor.kind==='car'){car(actor,false);continue;}
        const [x,y]=project([actor.x,actor.z]);ctx.beginPath();ctx.arc(x,y,4.2,0,Math.PI*2);
        ctx.fillStyle=actor.kind==='pedestrian'?'#a64468':'#865387';ctx.fill();ctx.lineWidth=1;ctx.strokeStyle='#fff';ctx.stroke();
    }
    pin(ctx,project(scene.nodes[scene.start]),'A','#197865',-14);
    pin(ctx,project(scene.nodes[scene.goal]),'B',frame.state==='no_route'?'#9c4643':'#bd6a23',-14);
    car(frame,true);
    // Map coordinates increase southward. North is up in the overview.
    const nx=width-30,ny=83;
    ctx.fillStyle='#264339';ctx.beginPath();ctx.moveTo(nx,ny-8);ctx.lineTo(nx+4.3,ny+6);
    ctx.lineTo(nx,ny+2);ctx.lineTo(nx-4.3,ny+6);ctx.closePath();ctx.fill();
    ctx.textAlign='center';ctx.font='bold 9px '+FONT;ctx.fillText('Հս',nx,ny-14);
    const unit=base.scale*3;
    const options=[5,10,20,50,100,200,500,1000];
    const metres=options.filter(n=>n*unit<=72).pop()??options[0];
    const x=width-22-metres*unit,y=height-36;
    ctx.strokeStyle='#344c43';ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(x,y-4);ctx.lineTo(x,y);ctx.lineTo(width-22,y);ctx.lineTo(width-22,y-4);ctx.stroke();
    ctx.fillStyle='#344c43';ctx.font='600 10px '+FONT;ctx.textAlign='center';ctx.fillText(metres+' մ',x+metres*unit/2,y-9);
}
