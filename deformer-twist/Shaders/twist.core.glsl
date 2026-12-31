#ifndef CLAY_TWIST_CORE_GLSL
#define CLAY_TWIST_CORE_GLSL

const float CLAY_TWIST_EPS = 1e-6;

vec3 clayTwistEvaluate(vec3 inputPoint,
                        float weight,
                        float angleRadians,
                        mat4 axisToMesh)
{
    float saturatedWeight = claySaturatedWeight(weight);
    if (abs(angleRadians) < CLAY_TWIST_EPS ||
        saturatedWeight <= CLAY_TWIST_EPS) {
        return inputPoint;
    }

    mat4 meshToAxis = inverse(axisToMesh);
    vec3 axisPoint = (meshToAxis * vec4(inputPoint, 1.0)).xyz;

    float theta = angleRadians * axisPoint.y * saturatedWeight;
    float s = sin(theta);
    float c = cos(theta);
    vec3 twistedAxisPoint = vec3(
        axisPoint.x * c - axisPoint.z * s,
        axisPoint.y,
        axisPoint.x * s + axisPoint.z * c);

    return (axisToMesh * vec4(twistedAxisPoint, 1.0)).xyz;
}

mat3 clayTwistJacobian(vec3 inputPoint,
                       float weight,
                       float angleRadians,
                       mat4 axisToMesh)
{
    float saturatedWeight = claySaturatedWeight(weight);
    if (abs(angleRadians) < CLAY_TWIST_EPS ||
        saturatedWeight <= CLAY_TWIST_EPS) {
        return mat3(1.0);
    }

    mat4 meshToAxis = inverse(axisToMesh);
    vec3 p = (meshToAxis * vec4(inputPoint, 1.0)).xyz;
    float k = angleRadians * saturatedWeight;
    float theta = k * p.y;
    float s = sin(theta);
    float c = cos(theta);

    mat3 axisJacobian = mat3(
        vec3(c, 0.0, s),
        vec3(-k * (p.x * s + p.z * c), 1.0, k * (p.x * c - p.z * s)),
        vec3(-s, 0.0, c));
    return mat3(axisToMesh) * axisJacobian * mat3(meshToAxis);
}

vec3 clayTwistTransformNormalWithNormalTransform(mat3 normalTransform,
                                                 vec3 inputNormal)
{
    return clayNormalizeOr(normalTransform * inputNormal, inputNormal);
}

vec3 clayTwistTransformNormalWithJacobian(mat3 jacobian, vec3 inputNormal)
{
    mat3 normalTransform = transpose(inverse(jacobian));
    return clayTwistTransformNormalWithNormalTransform(normalTransform,
                                                      inputNormal);
}

vec3 clayTwistEvaluateNormal(vec3 inputPoint,
                             vec3 inputNormal,
                             float weight,
                             float angleRadians,
                             mat4 axisToMesh)
{
    mat3 jacobian = clayTwistJacobian(inputPoint,
                                      weight,
                                      angleRadians,
                                      axisToMesh);
    return clayTwistTransformNormalWithJacobian(jacobian, inputNormal);
}

vec4 clayTwistTransformTangentFrameWithTransforms(mat3 jacobian,
                                                  mat3 normalTransform,
                                                  vec3 inputNormal,
                                                  vec4 inputFrame)
{
    mat3 frame = clayMat3FromQuat(inputFrame);
    vec3 normal = clayNormalizeOr(normalTransform * inputNormal,
                                  normalTransform * frame[2]);
    return clayTangentFrame(jacobian * frame[0], normal);
}

vec4 clayTwistTransformTangentFrameWithJacobian(mat3 jacobian,
                                                vec3 inputNormal,
                                                vec4 inputFrame)
{
    mat3 normalTransform = transpose(inverse(jacobian));
    return clayTwistTransformTangentFrameWithTransforms(jacobian,
                                                       normalTransform,
                                                       inputNormal,
                                                       inputFrame);
}

vec4 clayTwistEvaluateTangentFrame(vec3 inputPoint,
                                   vec3 inputNormal,
                                   vec4 inputFrame,
                                   float weight,
                                   float angleRadians,
                                   mat4 axisToMesh)
{
    mat3 jacobian = clayTwistJacobian(inputPoint,
                                      weight,
                                      angleRadians,
                                      axisToMesh);
    return clayTwistTransformTangentFrameWithJacobian(jacobian,
                                                     inputNormal,
                                                     inputFrame);
}

#endif
