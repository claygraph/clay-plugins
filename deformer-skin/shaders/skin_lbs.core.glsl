#ifndef CLAY_SKIN_LBS_CORE_GLSL
#define CLAY_SKIN_LBS_CORE_GLSL

const float CLAY_SKIN_EPS = 1e-5;

vec3 claySkinEvaluateVertex(int vertexIndex, vec3 inputPoint) {
    int influenceCount = claySkinInfluenceCount();
    vec3 result = inputPoint;

    if (influenceCount > 0) {
        vec4 bindPoint = claySkinGeomBindTransform() * vec4(inputPoint, 1.0);
        vec3 accum = vec3(0.0);
        float totalWeight = 0.0;
        int offset = claySkinHasConstantInfluences()
            ? 0
            : influenceCount * vertexIndex;

        for (int i = 0; i < influenceCount; ++i) {
            vec2 influence = claySkinInfluence(offset + i);
            int jointIndex = int(influence.x);
            float jointWeight = influence.y;
            if (jointIndex >= 0 && jointWeight > CLAY_SKIN_EPS) {
                accum += (claySkinJointTransform(jointIndex) * bindPoint).xyz *
                         jointWeight;
                totalWeight += jointWeight;
            }
        }

        if (totalWeight > CLAY_SKIN_EPS)
            result = claySkinToMeshLocal(accum);
    }

    return result;
}

mat3 claySkinEvaluateLinearTransform(int vertexIndex) {
    int influenceCount = claySkinInfluenceCount();
    mat3 result = mat3(1.0);

    if (influenceCount > 0) {
        mat4 geomBind = claySkinGeomBindTransform();
        mat4 meshFromSkeleton = claySkinMeshFromSkeletonTransform();
        mat3 accum = mat3(0.0);
        float totalWeight = 0.0;
        int offset = claySkinHasConstantInfluences()
            ? 0
            : influenceCount * vertexIndex;

        for (int i = 0; i < influenceCount; ++i) {
            vec2 influence = claySkinInfluence(offset + i);
            int jointIndex = int(influence.x);
            float jointWeight = influence.y;
            if (jointIndex >= 0 && jointWeight > CLAY_SKIN_EPS) {
                mat4 skinXform =
                    meshFromSkeleton * claySkinJointTransform(jointIndex) *
                    geomBind;
                accum += mat3(skinXform) * jointWeight;
                totalWeight += jointWeight;
            }
        }

        if (totalWeight > CLAY_SKIN_EPS)
            result = accum;
    }

    return result;
}

vec3 claySkinTransformNormalWithNormalTransform(mat3 normalTransform,
                                                vec3 inputNormal) {
    return clayNormalizeOr(normalTransform * inputNormal, inputNormal);
}

vec3 claySkinTransformNormalWithLinear(mat3 linear, vec3 inputNormal) {
    mat3 normalTransform = transpose(inverse(linear));
    return claySkinTransformNormalWithNormalTransform(normalTransform,
                                                     inputNormal);
}

vec3 claySkinEvaluateNormal(int vertexIndex, vec3 inputNormal) {
    mat3 linear = claySkinEvaluateLinearTransform(vertexIndex);
    return claySkinTransformNormalWithLinear(linear, inputNormal);
}

vec4 claySkinTransformTangentFrameWithTransforms(mat3 linear,
                                                 mat3 normalTransform,
                                                 vec3 inputNormal,
                                                 vec4 inputFrame) {
    mat3 frame = clayMat3FromQuat(inputFrame);
    vec3 normal = clayNormalizeOr(normalTransform * inputNormal,
                                  normalTransform * frame[2]);
    return clayTangentFrame(linear * frame[0], normal);
}

vec4 claySkinTransformTangentFrameWithLinear(mat3 linear,
                                             vec3 inputNormal,
                                             vec4 inputFrame) {
    mat3 normalTransform = transpose(inverse(linear));
    return claySkinTransformTangentFrameWithTransforms(linear,
                                                      normalTransform,
                                                      inputNormal,
                                                      inputFrame);
}

vec4 claySkinEvaluateTangentFrame(int vertexIndex,
                                  vec3 inputNormal,
                                  vec4 inputFrame) {
    mat3 linear = claySkinEvaluateLinearTransform(vertexIndex);
    return claySkinTransformTangentFrameWithLinear(linear,
                                                  inputNormal,
                                                  inputFrame);
}

#endif
