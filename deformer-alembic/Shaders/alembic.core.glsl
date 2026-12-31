vec3 transportTangent(vec3 v, vec3 e1, vec3 e2, vec3 d1, vec3 d2) {
    float a = dot(e1,e1), b = dot(e1,e2), c = dot(e2,e2);
    float det = a*c-b*b;
    if (abs(det) < 1e-20) return v;
    float x = dot(v,e1), y = dot(v,e2);
    return d1*((c*x-b*y)/det) + d2*((a*y-b*x)/det);
}

vec3 clayAlembicNormal(vec3 a, vec3 b, float alpha) {
    return clayNormalizeOr(mix(a, b, alpha), vec3(0, 1, 0));
}

vec4 clayAlembicTangentFrame(vec4 restFrame, vec3 normal,
    vec3 e1, vec3 e2, vec3 d1, vec3 d2) {
    vec3 tangent = transportTangent(clayMat3FromQuat(restFrame)[0], e1, e2, d1, d2);
    return clayTangentFrame(tangent, normal);
}
