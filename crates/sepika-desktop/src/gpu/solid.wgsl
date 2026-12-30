struct Camera {
    right: vec4f,
    down: vec4f,
    depth: vec4f,
    screen: vec4f,
    beam: vec4f,
}
@group(0) @binding(0) var<uniform> camera: Camera;
@group(0) @binding(1) var<storage,read> flags: array<u32>;

struct Vertex {
    @builtin(position) pos: vec4f,
    @location(0) point: vec3f,
    @location(1) @interpolate(flat) id: u32,
    @location(2) @interpolate(flat) kind: u32,
}
@vertex fn vs(@location(0) local:vec3f, @location(1) origin:vec3f,
        @location(2) x:vec3f, @location(3) y:vec3f, @location(4) z:vec3f,
        @location(5) id:u32, @location(6) kind:u32) -> Vertex {
    let p = origin + x*local.x + y*local.y + z*local.z;
    let h = dot(camera.right.xyz,p)-camera.right.w;
    let v = dot(camera.down.xyz,p)-camera.down.w;
    let d = dot(camera.depth.xyz,p)-camera.depth.w;
    let w = max(0.05,1.-camera.beam.w*d);
    let clip = camera.screen.xy*w + vec2f(h,v)*camera.screen.zw;
    return Vertex(vec4f(clip,0.5*w-0.18*d,w),p,id,kind);
}
struct Fragment {
    @location(0) color:vec4f,
    @location(1) id:u32,
}
@fragment fn fs(input:Vertex)->Fragment {
    let normal = normalize(cross(dpdx(input.point),dpdy(input.point)));
    let light = abs(dot(normal,normalize(vec3f(0.34,-0.58,0.85))));
    var base = camera.beam.rgb;
    if input.kind == 1u {base = vec3f(0.24,0.39,0.47);}
    if input.kind == 2u {base = vec3f(0.54,0.72,0.68);}
    let flag = flags[input.id];
    if flag==1u {base=vec3f(1.,0.72,0.18);}
    if flag==2u {base=vec3f(1.,0.42,0.13);}
    let rgb = base*(0.68+0.35*light)+vec3f(0.035);
    return Fragment(vec4f(rgb,1.),input.id+1u);
}
