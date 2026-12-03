import {routeForFrame} from './atlas.js';
// Moving objects use the recorded poses of the same CitySim that drives the map.
import {MeshBuilder} from "./engine.js";
import {signalHeads} from "./scenery.js";

const TAU = 2 * Math.PI;
const PAINT = ["#f2ad48", "#7ba2b8", "#b47163", "#e0d5bc", "#83966c", "#b68aa0"];
const COATS = ["#d48655", "#6e9da9", "#b65c57", "#8c77a3", "#c7a155"];
const SKIN = ["#d99a73", "#ab7654", "#edbd95", "#936747"];
const GLASS = "#405f70";
const TIRE = "#263337";
const ROUTE = "#46d9be";
const MUTED_ROUTE = "#3d827d";
const signalCache = new WeakMap();
const TYRE_RADIUS_M = .33;

// Store no-slip wheel travel for random-access replay. A point at (longitudinal f,
// lateral d) from the rear axle advances hypot(1-d*k, f*k) metres per axle metre.
export function prepareWheels(trip) {
    if (!trip.physics) return;
    const {widthM,wheelbaseM} = trip.physics, last = new Map();
    const halfTrack = widthM * (3.8 / 8);
    function update(vehicle,id) {
        const previous = last.get(id), k = Math.tan(vehicle.steerRad) / wheelbaseM;
        const station = vehicle.stationM;
        const ratio = [0,wheelbaseM].flatMap(f =>
            [-halfTrack,halfTrack].map(d => Math.hypot(1-d*k,f*k)));
        const ds = previous ? station - previous.station : 0;
        const phase = ratio.map((value,i) => previous ? previous.phase[i]
            - ds * .5 * (previous.ratio[i] + value) / TYRE_RADIUS_M : 0);
        last.set(id,{station,ratio,phase});
        vehicle.wheelPhase = phase;
    }
    for (const frame of trip.frames) {
        update(frame,'ego');
        for (const actor of frame.actors) if (actor.kind === 'car') update(actor,actor.id);
    }
}

function placement(object) {
    const c = Math.cos(object.heading), s = Math.sin(object.heading);
    return (forward, height, side) =>
        [object.x + c * forward - s * side, height, object.z + s * forward + c * side];
}

function localBox(mesh, at, yaw, f, h, s, length, height, width, color) {
    mesh.box(...at(f, h, s), length, height, width, color, yaw);
}

function ellipse(mesh, at, f, h, s, rx, rz, color, segments = 12) {
    const center = at(f, h, s);
    let last = at(f + rx, h, s);
    for (let i = 1; i <= segments; i++) {
        const t = i * TAU / segments;
        const next = at(f + rx * Math.cos(t), h, s + rz * Math.sin(t));
        mesh.tri(center, next, last, color);
        last = next;
    }
}

// Width, roof height and length vary along the body, keeping bonnets and windows sloped.
function shell(mesh, at, sections, paint, capColor, sideColor = paint) {
    const rings = sections.map(([f, width, base, top]) =>
        [at(f, base, -width), at(f, top, -width), at(f, top, width), at(f, base, width)]);
    for (let i = 1; i < rings.length; i++) {
        const before = rings[i - 1], after = rings[i];
        mesh.quad(before[0], before[1], after[1], after[0], sideColor);
        mesh.quad(before[1], before[2], after[2], after[1], paint);
        mesh.quad(before[2], before[3], after[3], after[2], sideColor);
    }
    mesh.quad(...rings[0], capColor);
    mesh.quad(...rings[rings.length - 1], capColor);
}

function wheel(mesh, at, f, side, detailed, phase = 0, radius = 1.45) {
    const outer = side * 3.62, front = side * 3.98;
    const h = radius + .07, rimRadius = radius * (.77/1.45), sides = detailed ? 10 : 6;
    let a = at(f + radius, h, outer);
    let b = at(f + radius, h, front);
    const rimAt = t => at(f + Math.cos(t + phase) * rimRadius, h + Math.sin(t + phase) * rimRadius, side * 4.0);
    let rim = rimAt(0);
    const hub = at(f, h, side * 4.0);
    for (let i = 1; i <= sides; i++) {
        const t = i * TAU / sides;
        const x = Math.cos(t), y = Math.sin(t);
        const nextA = at(f + x * radius, h + y * radius, outer);
        const nextB = at(f + x * radius, h + y * radius, front);
        mesh.quad(a, nextA, nextB, b, TIRE);
        mesh.tri(at(f, h, front), b, nextB, TIRE);
        const nextRim = rimAt(t);
        mesh.tri(hub, rim, nextRim, detailed && (i % 2) ? "#849396" : "#b7c7c7");
        [a, b, rim] = [nextA, nextB, nextRim];
    }
}

// The mesh's full extents are 14 units nose to tail and 8 across the tyres.
// For the measured drives, fit those extents and the two axles to the simulated car.
function car(mesh, data, hero, detailed, braking, physics) {
    const center = placement(data);
    let at = center;
    let axleFront = 4.05, axleRear = -4.35;
    let frontWheelAt;
    const scale = physics?.worldUnitsPerMetre;
    if (physics) {
        const forwardScale = physics.lengthM * scale / 14, sideScale = physics.widthM * scale / 8;
        // The physics length is measured at the bumpers. Mirrors can extend past the body.
        at = (f,h,s) => center(f * forwardScale,h,s * sideScale);
        const rearToCenter = physics.lengthM / 2 - (physics.rearOverhangM ?? (physics.lengthM - physics.wheelbaseM) / 2);
        axleRear = -rearToCenter * scale / forwardScale;
        axleFront = (physics.wheelbaseM - rearToCenter) * scale / forwardScale;
        const original = mesh;
        mesh = {
            tri: original.tri.bind(original),
            quad: original.quad.bind(original),
            box: (x,y,z,length,height,width,color,yaw) =>
                original.box(x,y,z,length * forwardScale,height,width * sideScale,color,yaw),
        };
        // Rotate each front tyre about its own centre. Inner and outer steering
        // angles follow concentric paths (positive curvature is to the driver's right).
        frontWheelAt = (side) => {
            const offset = side * 3.8 * sideScale;
            const curvature = Math.tan(data.steerRad) / physics.wheelbaseM;
            const steer = Math.atan2(physics.wheelbaseM * curvature, 1 - offset / scale * curvature);
            const c = Math.cos(steer), s = Math.sin(steer), axle = axleFront * forwardScale;
            return (f,h,lateral) => {
                const df = f * forwardScale - axle, dl = lateral * sideScale - offset;
                return center(axle + c * df - s * dl,h,offset + s * df + c * dl);
            };
        };
    }
    const yaw = data.heading;
    const paint = hero ? "#2bbfa9" : PAINT[data.id % PAINT.length];
    const trim = "#33464c";
    ellipse(mesh, at, .40, .155, .36, 7.6, 4.25, "#344145", 10);
    shell(mesh, at, [[-6.85, 2.95, 1.0, 2.8], [-5.8, 3.63, .88, 3.11],
        [3.35, 3.64, .87, 3.22], [6.30, 3.23, 1.1, 2.78], [6.90, 2.69, 1.22, 2.49]],
        paint, paint);
    // Wraparound greenhouse. Each side is continuous glass with B-pillars and a painted sill.
    const low = 3.12, high = 5.02;
    const sides = [-1, 1];
    for (const s of sides) {
        mesh.quad(at(-4.35, low, s * 3.04), at(-2.83, high, s * 2.55),
            at(.52, high, s * 2.58), at(2.65, low + .05, s * 3.06), GLASS);
        mesh.quad(at(-1.48, low, s * 3.09), at(-1.25, high, s * 2.58),
            at(-.93, high, s * 2.58), at(-1.12, low, s * 3.09), trim);
    }
    mesh.quad(at(-4.35, low, 3.04), at(-2.83, high, 2.55), at(-2.83, high, -2.55),
        at(-4.35, low, -3.04), "#456777");
    mesh.quad(at(2.65, low + .05, -3.06), at(.52, high, -2.58),
        at(.52, high, 2.58), at(2.65, low + .05, 3.06), "#6d93a1");
    mesh.quad(at(-2.84, high, -2.55), at(-2.84, high, 2.55), at(.54, high, 2.58),
        at(.54, high, -2.58), hero ? "#70d3bf" : paint);
    if (detailed) {
        // Subtle sky reflections follow the sloped glass. A short rear wiper lies along its edge.
        const back = (fraction, side) => at(-4.35 + 1.52 * fraction - .018,
            low + (high - low) * fraction + .012, side * (3.04 - .49 * fraction));
        mesh.quad(back(.71, -.93), back(.71, .93), back(.79, .93),
            back(.79, -.93), "#5c8190");
        mesh.quad(back(.12, -.72), back(.12, .27), back(.15, .29),
            back(.15, -.72), "#344c55");
        localBox(mesh, at, yaw, -5.97, 3.09, 0, .42, .13, 5.48, paint);
    }
    for (const s of sides) {
        if (detailed) {
            const index = s < 0 ? 0 : 1;
            const radius = physics ? TYRE_RADIUS_M * scale : 1.45;
            wheel(mesh, at, axleRear, s, true, data.wheelPhase?.[index], radius);
            wheel(mesh, physics ? frontWheelAt(s) : at, axleFront, s, true, data.wheelPhase?.[index+2], radius);
            localBox(mesh, at, yaw, .83, 3.08, s * 3.87, .94, .42, .66, paint);
            localBox(mesh, at, yaw, -.62, 2.85, s * 3.65, .9, .14, .13, "#ced9d1");
            localBox(mesh, at, yaw, -.1, 1.17, s * 3.62, 6.9, .37, .22, trim);
        } else if (physics) {
            const radius = TYRE_RADIUS_M * scale;
            const curvature = Math.tan(data.steerRad) / physics.wheelbaseM;
            const sideM = s * 3.8 / 8 * physics.widthM;
            for (const f of [axleRear, axleFront]) {
                const angle = f === axleFront ? Math.atan2(physics.wheelbaseM * curvature,1-sideM*curvature) : 0;
                localBox(mesh, at, yaw + angle, f, .85 * radius + .07, s * 3.8,
                    1.65 * radius, 1.70 * radius, .40, TIRE);
            }
        } else {
            for (const f of [axleRear, axleFront])
                localBox(mesh, at, yaw, f, 1.29, s * 3.67, 2.13, 2.14, .58, TIRE);
        }
        localBox(mesh, at, yaw, 6.66, 2.34, s * 2.17, .55, .44, 1.20, "#fff1be");
        localBox(mesh, at, yaw, -6.82, 2.44, s * 2.17, .25, .53, 1.44, physics && braking ? "#ff4738" : "#994a43");
        localBox(mesh, at, yaw, -6.97, 2.52, s * 2.17, .09, .18, 1.25,
            braking ? "#ff8664" : "#f16f62");
    }
    localBox(mesh, at, yaw, -6.88, 1.56, 0, .20, .57, 5.1, trim);
    localBox(mesh, at, yaw, -7.0, 1.87, 0, .13, .47, 1.60, "#f0dfb0");
    if (detailed) {
        localBox(mesh, at, yaw, 6.88, 1.70, 0, .17, .42, 3.1, trim);
        localBox(mesh, at, yaw, -6.88, 2.54, 0, .13, .11, 3.40, physics && braking ? "#ff6960" : "#b34d4a");
        localBox(mesh, at, yaw, -6.92, 2.27, 0, .07, .17, .50, "#dce6db");
        if (hero) {
            // A pale racing stripe across the roof gives the player's car a signature from above.
            mesh.quad(at(-2.75, high + .035, .78), at(-2.75, high + .035, 1.14),
                at(.47, high + .035, 1.14), at(.47, high + .035, .78), "#e8ead6");
        }
    }
}

function laneRoute(mesh, scene, frame, overhead) {
    if (frame.state === "no_route") return;
    const points = routeForFrame(scene,frame);
    if (!points?.length) return;
    const start = frame.stationM + 3.1;  // Keep the guide in front of the bonnet.
    const width = overhead ? .94 : .40;
    const guide = scene.real && frame.routeVersion>0 ? '#d49c52' : overhead ? ROUTE : MUTED_ROUTE;
    for (let i = 1; i < points.length; i++) {
        const [end,ex,ez] = points[i];
        if (end <= start) continue;
        const [from,x,z] = points[i-1];
        const dx = ex-x, dz = ez-z, length = Math.hypot(dx,dz);
        if (length <= .001 || end <= from) continue;
        const p = Math.max(0,(start - from)/(end - from));
        const ox = -dz / length * width, oz = dx / length * width;
        const ax = x + p*dx, az = z + p*dz;
        mesh.quad([ax+ox,.22,az+oz],[ax-ox,.22,az-oz],[ex-ox,.22,ez-oz],
            [ex+ox,.22,ez+oz],guide);
    }
}

function limb(mesh, at, a, b, width, color) {
    const length = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    const df = -(b[1] - a[1]) * width / (2 * length);
    const dh = (b[0] - a[0]) * width / (2 * length);
    const around = ([f, h, side]) => [
        at(f + df, h + dh, side - width / 2), at(f - df, h - dh, side - width / 2),
        at(f - df, h - dh, side + width / 2), at(f + df, h + dh, side + width / 2)];
    const start = around(a), end = around(b);
    for (let i = 0; i < 4; i++) {
        const j = (i + 1) % 4;
        mesh.quad(start[i], start[j], end[j], end[i], color);
    }
}

function walker(mesh, actor, t) {
    const at = placement(actor), yaw = actor.heading;
    const phase = actor.moving === false ? 0 : Math.sin(t * 5.3 + actor.id * 1.7);
    const skin = SKIN[actor.id % SKIN.length];
    const coat = COATS[actor.id % COATS.length];
    ellipse(mesh, at, .4, .145, .36, 1.45, 1.23, "#424c4a", 7);
    for (const s of [-1, 1]) {
        const stride = s * phase;
        const ankle = [.72 * stride, .41 + Math.max(0, stride) * .24, s * .37];
        const knee = [.24 + .38 * stride, 1.41, s * .33];
        limb(mesh, at, [0, 2.74, s * .32], knee, .58, "#3c4c61");
        limb(mesh, at, knee, ankle, .48, "#3c4c61");
        localBox(mesh, at, yaw, ankle[0] + .14, ankle[1], ankle[2], .96, .42, .57, "#344045");
        const elbow = [-.13 - stride * .29, 3.47, s * .88];
        limb(mesh, at, [0, 4.43, s * .7], elbow, .48, coat);
        limb(mesh, at, elbow, [.14 - stride * .54, 2.86, s * .88], .40, skin);
    }
    localBox(mesh, at, yaw, 0, 3.58, 0, 1.04, 2.08, 1.43, coat);
    localBox(mesh, at, yaw, .11, 5.18, 0, 1.00, 1.13, 1.04, skin);
    localBox(mesh, at, yaw, .01, 5.65, 0, 1.12, .32, 1.11, "#463c37");
    if (actor.id % 2) {
        localBox(mesh, at, yaw, -.69, 3.74, 0, .46, 1.17, .95, "#daab58");
    } else {
        localBox(mesh, at, yaw, .48, 5.64, 0, .72, .18, 1.16, "#6c6151");
    }
}

function dog(mesh, actor, t) {
    const at = placement(actor), yaw = actor.heading;
    const phase = actor.moving === false ? 0 : Math.sin(8.8 * t + actor.id);
    const bob = Math.abs(phase) * .19;
    ellipse(mesh, at, .25, .13, .27, 2.7, 1.06, "#414949", 8);
    localBox(mesh, at, yaw, -.22, 1.61 + bob, 0, 3.12, 1.51, 1.46, "#ba8157");
    localBox(mesh, at, yaw, 1.35, 2.16 + bob, 0, 1.2, 1.49, 1.25, "#d79c65");
    localBox(mesh, at, yaw, 2.19, 2.74 + bob, 0, 1.35, 1.26, 1.38, "#d79c65");
    localBox(mesh, at, yaw, 2.93, 2.53 + bob, 0, .76, .52, .85, "#e7bf90");
    localBox(mesh, at, yaw, 3.26, 2.66 + bob, 0, .23, .31, .53, "#3c4541");
    for (const s of [-1, 1]) {
        mesh.tri(at(1.74, 3.10 + bob, .65 * s), at(2.24, 3.08 + bob, .62 * s),
            at(1.62, 3.88 + bob, .54 * s), "#9b694b");
        for (const f of [-1.24, .94]) {
            const step = phase * s * Math.sign(f);
            limb(mesh, at, [f, 1.36 + bob, s * .48],
                [f + step * .50, .24 + .2 * Math.max(0, step), s * .48], .35, "#aa7856");
        }
    }
    limb(mesh, at, [-1.65, 1.91 + bob, 0], [-2.57, 2.72 + bob, .30 * phase], .42, "#a9704c");
}

function route(mesh, scene, frame, overhead) {
    const planned = [[frame.x, frame.z], ...frame.path.slice(1).map(id => scene.nodes[id])];
    for (let i = 1; i < planned.length; i++) {
        const [x, z] = planned[i - 1], [ex, ez] = planned[i];
        const length = Math.hypot(ex - x, ez - z);
        if (length < .01) continue;
        const yaw = Math.atan2(ez - z, ex - x);
        const at = placement({x, z, heading: yaw});
        const lead = i === 1 ? 9 : 0;
        if (length <= lead) continue;
        const width = overhead ? 1.1 : .53;
        mesh.quad(at(lead, .22, -width), at(lead, .22, width), at(length, .22, width),
            at(length, .22, -width), overhead ? ROUTE : MUTED_ROUTE);
        // Paint each chevron at a fixed station on the street as the car approaches.
        const step = overhead ? 37 : 24;
        const origin = scene.nodes[frame.path[i - 1]];
        const progress = Math.hypot(x - origin[0], z - origin[1]);
        const first = 13 + step * Math.ceil((progress + lead - 13) / step) - progress;
        for (let f = first; f < length - 4; f += step) {
            const w = overhead ? 3.8 : 2.40;
            const end = at(f + w * .85, .26, 0), notch = at(f + w * .85 - 1.25, .26, 0);
            mesh.quad(at(f, .26, -w), at(f - .8, .26, -w + .55), notch, end, ROUTE);
            mesh.quad(at(f, .26, w), end, notch, at(f - .8, .26, w - .55), ROUTE);
        }
    }
}

function lightBulbs(mesh, scene, frame) {
    if (!signalCache.has(scene)) {
        const ids = new Map(scene.lights.map((id, i) => [id, i]));
        signalCache.set(scene, signalHeads(scene).map(head => ({
            ...head, index: 2 * ids.get(head.node) + (head.horizontal ? 0 : 1)
        })));
    }
    const colors = {r: "#fa6051", a: "#ffd155", g: "#87f7a6"};
    for (const head of signalCache.get(scene)) {
        const phase = frame.signals[head.index];
        if (!colors[phase]) continue;
        const c = Math.cos(head.yaw), s = Math.sin(head.yaw);
        const h = head.y + (phase === "r" ? 1.2 : phase === "g" ? -1.2 : 0);
        const center = [head.x + .045 * c, h, head.z + .045 * s];
        const face = t => [center[0] - .52 * s * Math.cos(t),
            h + .52 * Math.sin(t), center[2] + .52 * c * Math.cos(t)];
        let prev = face(0);
        for (let i = 1; i <= 8; i++) {
            const next = face(i * TAU / 8);
            mesh.tri(center, prev, next, colors[phase]);
            prev = next;
        }
    }
}

function marker(mesh, pos, isGoal, overhead) {
    // A curbside pennant is visible at street level without blocking passage.
    const [x, z] = pos, sign = isGoal ? 1 : -1;
    const color = isGoal ? "#f5ac4d" : "#4cd5b9";
    const px = x + sign * 15.8, pz = z - 15.8;
    mesh.box(px, 3.20, pz, .49, 6.4, .49, "#536768");
    mesh.quad([px, 6.55, pz], [px + sign * 4.7, 6.55, pz],
        [px + sign * 3.35, 5.21, pz], [px, 4.58, pz], color);
    // Overhead uses literal A/B glyphs drawn on medallions above the road surface.
    if (!overhead) return;
    const at = placement({x, z, heading: 0});
    ellipse(mesh, at, 0, .27, 0, 8.1, 8.1, "#253f43", 16);
    ellipse(mesh, at, 0, .30, 0, 7.0, 7.0, color, 16);
    const lines = isGoal
        ? [[-2.2, -3.4, -2.2, 3.4], [-2.2, -3.4, 1.0, -3.4], [1.0, -3.4, 2.4, -2.1],
            [2.4, -2.1, 1.1, -.25], [-2.2, -.25, 1.1, -.25], [1.1, -.25, 2.6, 1.7],
            [2.6, 1.7, 1.0, 3.4], [1.0, 3.4, -2.2, 3.4]]
        : [[-2.8, 3.4, -.12, -3.4], [-.12, -3.4, 2.8, 3.4], [-1.7, .8, 1.7, .8]];
    for (const [ax, az, bx, bz] of lines) {
        const d = Math.hypot(bx - ax, bz - az);
        const nx = -(bz - az) / d * .55, nz = (bx - ax) / d * .55;
        mesh.quad(at(ax - nx, .33, az - nz), at(ax + nx, .33, az + nz),
            at(bx + nx, .33, bz + nz), at(bx - nx, .33, bz - nz), "#203638");
    }
}

const STONES = ["#b17f69", "#9c9280", "#c59d78", "#8d8a7d", "#b88d77"];
function debris(mesh, scene, edge, t) {
    const a = scene.nodes[edge.a], b = scene.nodes[edge.b];
    const [x,z] = edge.point ?? [(a[0] + b[0]) / 2,(a[1] + b[1]) / 2];
    const yaw = Math.atan2(b[1] - a[1], b[0] - a[0]);
    const at = placement({x, z, heading: yaw});
    const age = Math.max(0, t - edge.time);
    if(scene.real){
        for (const side of [-8,8]) {
            mesh.box(...at(0,2,side), .85,2.1,11.8,'#d58a45',yaw);
            for(const off of [-3,0,3]) mesh.box(...at(-.48,2,side+off),.15,1.8,1.25,'#fff1ce',yaw);
            for(const off of [-4,4]) mesh.box(...at(0,.65,side+off),1.6,1.3,.75,'#705645',yaw);
        }
    }
    const [wx, wz] = edge.wall || [x, z];
    for (let i = 0; i < 19; i++) {
        const side = ((i * 13) % 31) - 15;
        const across = ((i * 5) % 13) - 6;
        const dest = at(across, 0, side);
        const f = Math.min(1, Math.max(0, (age - (i % 5) * .055) / .78));
        const cx = wx + (dest[0] - wx) * f, cz = wz + (dest[2] - wz) * f;
        const radius = .88 + ((i * 7) % 9) * .27;
        const h = (1 - f) * (4 + i % 7) + 7 * f * (1 - f);
        mesh.box(cx, h + radius * .5, cz, radius * 1.55, radius, radius * 1.12,
            STONES[i % STONES.length], yaw + i * .77 + f);
    }
    if (age < 2.4) {
        for (let i = 0; i < 8; i++) {
            const f = Math.min(age / .85, 1);
            const dx = Math.sin(i * 2.4), dz = Math.cos(i * 2.4);
            const sx = wx + (x - wx) * f + dx * (1.2 + age * 3.6);
            const sz = wz + (z - wz) * f + dz * (1.1 + age * 3.3);
            const r = (2.4 - age) * (1 + (i % 3) * .2);
            mesh.box(sx, 1.4 + age * 3.2 + (i % 3), sz, r, r * .72, r, "#c8b39a", i * .7);
        }
    }
}

export function buildMotion(scene, frame, mode = "chase", mesh = new MeshBuilder(), physics = null) {
    mesh.clear();
    const overhead = mode === "map" || mode === "overview";
    if (physics) laneRoute(mesh, scene, frame, overhead);
    else route(mesh, scene, frame, overhead);
    marker(mesh, scene.nodes[scene.start], false, overhead);
    marker(mesh, scene.nodes[scene.goal], true, overhead);
    lightBulbs(mesh, scene, frame);
    for (const edge of frame.blocked) debris(mesh, scene, edge, frame.t);
    for (const actor of frame.actors) {
        if (actor.kind === "car") {
            const near = !overhead && Math.hypot(actor.x - frame.x, actor.z - frame.z) < 128;
            car(mesh, actor, false, near, physics && brakeLights(actor), physics);
        } else if (actor.kind === "pedestrian") {
            walker(mesh, actor, frame.t);
        } else if (actor.kind === "animal") {
            dog(mesh, actor, frame.t);
        }
    }
    const braking = physics ? brakeLights(frame) : frame.speed < 1 && frame.state !== "arrived";
    car(mesh, frame, true, true, braking, physics);
    return mesh;
}

function brakeLights(car) {
    return car.accelMps2 < -.15 || (car.speedMps < .10 &&
        (car.state === 'signal' || car.state === 'traffic' || car.state === 'following'));
}
