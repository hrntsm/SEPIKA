struct Out {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) bounds: vec2<f32>,
};

@vertex fn vs(@builtin(vertex_index) i:u32, @location(0) line:vec4<f32>,
              @location(1) spec:vec4<f32>, @location(2) color:vec4<f32>) -> Out {
    let corners = array<vec2<f32>,6>(vec2(-1.,-1.),vec2(1.,-1.),vec2(-1.,1.),
        vec2(-1.,1.),vec2(1.,-1.),vec2(1.,1.));
    let d = line.zw - line.xy;
    let axis = normalize(d);
    let b = vec2(length(d),spec.z)*0.5;
    let offset = corners[i]*(b+vec2(1.));
    let p = (line.xy+line.zw)*0.5 + axis*offset.x + vec2(-axis.y,axis.x)*offset.y;
    let clip = p / spec.xy * vec2(2.,-2.) + vec2(-1.,1.);
    return Out(vec4(clip,0.,1.),color,offset,vec2(b.x,select(b.y,-b.y,spec.w>0.)));
}

@fragment fn fs(in:Out)->@location(0) vec4<f32> {
    var a = in.color.a;
    if in.bounds.y < 0. {
        let p = fract(in.uv/16.+vec2(.5))-vec2(.5);
        a *= 1.-smoothstep(.022,.076,length(p));
    } else {
        let q = abs(in.uv)-in.bounds;
        a *= clamp(.5-max(q.x,q.y),0.,1.);
    }
    return vec4(in.color.rgb*a, a);
}
