// A small WebGL renderer for city geometry. World Y is height; X/Z match the 2D map.
const colors = new Map();

function rgb(hex) {
    if (!colors.has(hex)) {
        let digits = hex.slice(1);
        if (digits.length === 3) {
            digits = [...digits].map(c => c + c).join("");
        }
        const n = Number.parseInt(digits, 16);
        colors.set(hex, [(n >> 16 & 255) / 255, (n >> 8 & 255) / 255, (n & 255) / 255]);
    }
    return colors.get(hex);
}

function cross(a, b) {
    return [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
}

function minus(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function dot(a, b) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

function unit(vector) {
    const length = Math.hypot(...vector) || 1;
    return vector.map(value => value / length);
}

export class MeshBuilder {
    constructor() {
        this.storage = new Float32Array(4096);
        this.used = 0;
    }

    get vertices() {
        return this.storage.subarray(0, this.used);
    }

    clear() {
        this.used = 0;
    }

    toFloat32Array() {
        return this.vertices;
    }

    tri(a, b, c, color) {
        let buffer = this.storage;
        if (this.used + 27 > buffer.length) {
            this.storage = new Float32Array(buffer.length * 2);
            this.storage.set(buffer);
            buffer = this.storage;
        }
        const ax = b[0] - a[0], ay = b[1] - a[1], az = b[2] - a[2];
        const bx = c[0] - a[0], by = c[1] - a[1], bz = c[2] - a[2];
        let nx = ay*bz - az*by, ny = az*bx - ax*bz, nz = ax*by - ay*bx;
        const length = Math.hypot(nx, ny, nz) || 1;
        nx /= length;
        ny /= length;
        nz /= length;
        const tint = rgb(color);
        for (const position of [a, b, c]) {
            const offset = this.used;
            buffer[offset] = position[0];
            buffer[offset + 1] = position[1];
            buffer[offset + 2] = position[2];
            buffer[offset + 3] = nx;
            buffer[offset + 4] = ny;
            buffer[offset + 5] = nz;
            buffer[offset + 6] = tint[0];
            buffer[offset + 7] = tint[1];
            buffer[offset + 8] = tint[2];
            this.used += 9;
        }
    }

    quad(a, b, c, d, color) {
        this.tri(a, b, c, color);
        this.tri(a, c, d, color);
    }

    box(cx, cy, cz, sx, sy, sz, color, yaw = 0) {
        const ca = Math.cos(yaw), sa = Math.sin(yaw);
        const corner = (x, y, z) => [cx + x*ca - z*sa, cy + y, cz + x*sa + z*ca];
        const x = sx / 2, y = sy / 2, z = sz / 2;
        const bottom = [corner(-x,-y,-z), corner(x,-y,-z), corner(x,-y,z), corner(-x,-y,z)];
        const top = bottom.map(([px, py, pz]) => [px, py + sy, pz]);
        this.quad(bottom[0], bottom[1], bottom[2], bottom[3], color);
        this.quad(top[3], top[2], top[1], top[0], color);
        for (let i = 0; i < 4; ++i) {
            const j = (i + 1) % 4;
            this.quad(bottom[i], top[i], top[j], bottom[j], color);
        }
    }

    cylinder(cx, cy, cz, radius, height, sides, color) {
        const count = Math.max(3, Math.floor(sides));
        const low = [cx, cy - height / 2, cz], high = [cx, cy + height / 2, cz];
        let a = [cx + radius, low[1], cz];
        let topA = [cx + radius, high[1], cz];
        for (let i = 1; i <= count; ++i) {
            const angle = (i % count) * 2 * Math.PI / count;
            const x = cx + Math.cos(angle)*radius, z = cz + Math.sin(angle)*radius;
            const b = [x, low[1], z], topB = [x, high[1], z];
            this.quad(a, topA, topB, b, color);
            this.tri(high, topB, topA, color);
            this.tri(low, a, b, color);
            a = b;
            topA = topB;
        }
    }
}

const sceneVertex = `
attribute vec3 aPosition, aNormal, aColor;
uniform mat4 uView, uProjection;
uniform vec3 uEye;
uniform vec2 uWeatherOrigin;
varying mediump vec3 vRelative;
varying mediump vec3 vColor;
varying mediump float vDepth;
void main() {
    vec4 camera = uView * vec4(aPosition, 1.0);
    gl_Position = uProjection * camera;
    vec3 n = aNormal;
    if (dot(n, uEye - aPosition) < 0.0) n = -n;
    vec3 sun = normalize(vec3(-0.58, 0.78, -0.34));
    float light = max(dot(n, sun), 0.0);
    float sky = 0.5 + 0.5*n.y;
    vec3 ambient = mix(vec3(0.61,0.65,0.72), vec3(0.80,0.84,0.85), sky);
    vColor = aColor * (ambient + light * vec3(0.32,0.26,0.18));
    vDepth = -camera.z;
    vRelative = vec3(aPosition.x - uWeatherOrigin.x, aPosition.y, aPosition.z - uWeatherOrigin.y);
}`;

const sceneFragment = `
precision mediump float;
uniform float uFog, uWeatherRange;
uniform vec3 uCameraOffset;
varying mediump vec3 vRelative;
varying mediump vec3 vColor;
varying mediump float vDepth;
void main() {
    float haze = smoothstep(230.0, 1100.0, vDepth) * uFog;
    vec3 color = mix(vColor, vec3(0.75,0.83,0.84), haze);
    if (uWeatherRange > 0.0) {
        // Fog beyond the vehicle is measured from the sensor. The chase camera
        // also sees the strip from the car to its eye, so the foreground stays readable.
        float along = clamp(dot(vRelative.xz, uCameraOffset.xy), 0.0, uCameraOffset.z);
        vec2 offset = (vRelative.xz - along*uCameraOffset.xy) / uWeatherRange;
        float distanceInRanges = min(length(offset), 5.0);
        float height = smoothstep(4.0, 42.0, vRelative.y);
        float transmission = exp(-1.12 * distanceInRanges*distanceInRanges * mix(1.0, 0.64, height));
        vec3 mist = mix(vec3(0.78,0.82,0.82), vec3(0.81,0.85,0.86), height);
        color = mix(mist, color, transmission);
    }
    gl_FragColor = vec4(color, 1.0);
}`;

const skyVertex = `
attribute vec2 aPosition;
uniform vec3 uForward, uRight, uUp;
uniform vec2 uField;
varying mediump vec3 vRay;
void main() {
    gl_Position = vec4(aPosition, 0., 1.);
    vRay = uForward + uRight*aPosition.x*uField.x + uUp*aPosition.y*uField.y;
}`;

const skyFragment = `
precision mediump float;
uniform float uOvercast;
varying mediump vec3 vRay;
void main() {
    vec3 ray = normalize(vRay);
    float altitude = max(0.0, ray.y);
    vec3 sky = mix(vec3(0.88,0.85,0.76), vec3(0.41,0.64,0.77), smoothstep(-0.02, 0.40, altitude));
    sky = mix(sky, vec3(0.28,0.53,0.71), smoothstep(0.35, 1.0, altitude));
    vec3 sun = normalize(vec3(-0.58, 0.78, -0.34));
    float facing = max(0.0, dot(ray, sun));
    sky += vec3(0.14,0.12,0.065) * pow(facing, 14.0);
    sky = mix(sky, vec3(1.0,0.94,0.77), smoothstep(0.9987,0.99925,facing));
    // Two distant ridgelines tie the horizon to the streets beyond the city boundary.
    float bearing = atan(ray.z, ray.x + 0.00001);
    float ridge = 0.028 + 0.014*sin(3.0*bearing + 0.4) + 0.009*cos(7.0*bearing - 0.2)
                        + 0.004*sin(15.0*bearing);
    sky = mix(vec3(0.63,0.72,0.75), sky, smoothstep(ridge - 0.002, ridge, ray.y));
    float nearRidge = ridge*0.37 + 0.006*sin(5.0*bearing);
    sky = mix(vec3(0.58,0.68,0.68), sky, smoothstep(nearRidge - 0.002, nearRidge, ray.y));
    if (uOvercast > 0.0) {
        sky = mix(vec3(0.80,0.84,0.85), vec3(0.67,0.75,0.80), smoothstep(0.0, 0.62, ray.y));
    }
    gl_FragColor = vec4(sky, 1.0);
}`;

function linkProgram(gl, vertexSource, fragmentSource, attributes, uniforms) {
    const handle = gl.createProgram();
    const shaders = [];
    try {
        for (const [kind, source] of [[gl.VERTEX_SHADER, vertexSource], [gl.FRAGMENT_SHADER, fragmentSource]]) {
            const shader = gl.createShader(kind);
            shaders.push(shader);
            gl.shaderSource(shader, source);
            gl.compileShader(shader);
            if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(shader));
            gl.attachShader(handle, shader);
        }
        gl.linkProgram(handle);
        if (!gl.getProgramParameter(handle, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(handle));
        const locations = { handle };
        for (const name of attributes) locations[name] = gl.getAttribLocation(handle, name);
        for (const name of uniforms) locations[name] = gl.getUniformLocation(handle, name);
        return locations;
    } catch (error) {
        gl.deleteProgram(handle);
        throw error;
    } finally {
        for (const shader of shaders) gl.deleteShader(shader);
    }
}

function cameraFrame(eye, target, worldUp) {
    const forward = unit(minus(target, eye));
    if (!worldUp || Math.abs(dot(forward, worldUp)) > 0.999) {
        worldUp = Math.abs(forward[1]) > 0.999 ? [0, 0, -1] : [0, 1, 0];
    }
    const right = unit(cross(forward, worldUp));
    const up = cross(right, forward);
    const view = new Float32Array([
        right[0], up[0], -forward[0], 0,
        right[1], up[1], -forward[1], 0,
        right[2], up[2], -forward[2], 0,
        -dot(right,eye), -dot(up,eye), dot(forward,eye), 1
    ]);
    return { forward, up, right, view };
}

function projection(aspect, ortho, fov) {
    const near = ortho ? 1 : 0.65, far = 6000;
    if (ortho) {
        return new Float32Array([
            1 / (ortho*aspect),0,0,0, 0,1/ortho,0,0,
            0,0,-2/(far-near),0, 0,0,-(far+near)/(far-near),1
        ]);
    }
    const f = 1 / Math.tan(fov * Math.PI / 360);
    return new Float32Array([
        f/aspect,0,0,0, 0,f,0,0,
        0,0,-(far+near)/(far-near),-1, 0,0,-2*far*near/(far-near),0
    ]);
}

export class CityGL {
    constructor(canvas) {
        const options = { alpha: false, antialias: true, depth: true, powerPreference: "high-performance" };
        const gl = canvas.getContext("webgl", options);
        if (!gl) throw Error("WebGL is unavailable.");
        this.canvas = canvas;
        this.gl = gl;
        this.scene = linkProgram(gl, sceneVertex, sceneFragment,
            ["aPosition", "aNormal", "aColor"], ["uView", "uProjection", "uEye", "uFog", "uWeatherOrigin", "uWeatherRange", "uCameraOffset"]);
        this.sky = linkProgram(gl, skyVertex, skyFragment,
            ["aPosition"], ["uRight", "uUp", "uForward", "uField", "uOvercast"]);
        this.skyBuffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this.skyBuffer);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1,-1, 3,-1, -1,3]), gl.STATIC_DRAW);
    }

    upload(builder) {
        const mesh = { buffer: this.gl.createBuffer(), count: 0, capacity: 0 };
        this.update(mesh, builder);
        return mesh;
    }

    update(mesh, builder) {
        const gl = this.gl, data = builder.toFloat32Array();
        gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer);
        if (data.byteLength > mesh.capacity) {
            gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
            mesh.capacity = data.byteLength;
        } else if (data.byteLength) {
            gl.bufferSubData(gl.ARRAY_BUFFER, 0, data);
        }
        mesh.count = data.length / 9;
        return mesh;
    }

    dispose(mesh) {
        if (mesh && mesh.buffer) {
            this.gl.deleteBuffer(mesh.buffer);
            mesh.buffer = null;
            mesh.count = 0;
        }
    }

    resize() {
        const canvas = this.canvas;
        const cssWidth = canvas.clientWidth || canvas.width || 1;
        const cssHeight = canvas.clientHeight || canvas.height || 1;
        const ratio = Math.min(globalThis.devicePixelRatio || 1, 1.6, Math.sqrt(2_300_000 / (cssWidth*cssHeight)));
        const width = Math.max(1, Math.round(cssWidth*ratio));
        const height = Math.max(1, Math.round(cssHeight*ratio));
        if (canvas.width !== width || canvas.height !== height) {
            canvas.width = width;
            canvas.height = height;
        }
        this.gl.viewport(0, 0, width, height);
        return width / height;
    }

    draw(staticMesh, liveMesh, options) {
        const gl = this.gl;
        if (gl.isContextLost()) return;
        const aspect = this.resize();
        const { eye, target, up, ortho = null, fov = 58 } = options;
        const weather = !ortho && options.atmosphere;
        const camera = cameraFrame(eye, target, up);
        const sky = this.sky;
        gl.disable(gl.DEPTH_TEST);
        gl.depthMask(false);
        gl.useProgram(sky.handle);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.skyBuffer);
        gl.enableVertexAttribArray(sky.aPosition);
        gl.vertexAttribPointer(sky.aPosition, 2, gl.FLOAT, false, 0, 0);
        gl.uniform1f(sky.uOvercast, weather ? 1 : 0);
        gl.uniform3fv(sky.uRight, camera.right);
        gl.uniform3fv(sky.uUp, camera.up);
        gl.uniform3fv(sky.uForward, camera.forward);
        const field = Math.tan(fov * Math.PI / 360);
        gl.uniform2f(sky.uField, aspect*field, field);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        gl.disableVertexAttribArray(sky.aPosition);

        const scene = this.scene;
        gl.depthMask(true);
        gl.enable(gl.DEPTH_TEST);
        gl.depthFunc(gl.LEQUAL);
        gl.clear(gl.DEPTH_BUFFER_BIT);
        gl.useProgram(scene.handle);
        gl.uniformMatrix4fv(scene.uView, false, camera.view);
        gl.uniformMatrix4fv(scene.uProjection, false, projection(aspect, ortho, fov));
        gl.uniform3fv(scene.uEye, eye);
        gl.uniform1f(scene.uFog, ortho ? 0 : 0.57);
        gl.uniform1f(scene.uWeatherRange, weather ? weather.range : 0);
        if (weather) {
            const [x, z] = weather.origin;
            const dx = eye[0] - x, dz = eye[2] - z;
            const dist = Math.hypot(dx, dz);
            gl.uniform2f(scene.uWeatherOrigin, x, z);
            gl.uniform3fv(scene.uCameraOffset, [dx / (dist || 1), dz / (dist || 1), dist]);
        }
        const layout = [scene.aPosition, scene.aNormal, scene.aColor];
        for (const attribute of layout) gl.enableVertexAttribArray(attribute);
        const meshes = [staticMesh, liveMesh];
        for (const group of meshes) {
            for (const mesh of (Array.isArray(group) ? group : [group])) {
                if (!mesh || !mesh.count) continue;
                gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer);
                layout.forEach((attribute, i) => gl.vertexAttribPointer(attribute, 3, gl.FLOAT, false, 36, 12*i));
                gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
            }
        }
        for (const attribute of layout) gl.disableVertexAttribArray(attribute);
    }
}
