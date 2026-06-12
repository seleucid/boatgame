struct VS_OUTPUT
{
    float4 clipPosition : SV_Position;
    float3 normal : TEXCOORD0;
    float4 color : TEXCOORD1;
    float3 worldPosition : TEXCOORD2;
    float2 effectUv : TEXCOORD3;
};

float Hash21(float2 value)
{
    return frac(sin(dot(value, float2(127.1, 311.7))) * 43758.5453);
}

float4 main(VS_OUTPUT input) : SV_Target
{
    const float3 lightDirection = normalize(float3(-0.35, 0.68, 0.64));
    const float ndotl = saturate(dot(normalize(input.normal), lightDirection));
    const float shade = 0.32 + 0.68 * ndotl;
    const float rim = pow(saturate(1.0 - abs(input.normal.z)), 2.0) * 0.12;
    const float alpha = saturate(input.color.a);
    const float translucentEffect = 1.0 - step(0.995, alpha);
    const float3 litHull = saturate(input.color.rgb * shade + rim);
    const float3 unlitFoamSpray = saturate(input.color.rgb * (0.94 + 0.10 * ndotl));
    const float coarse = Hash21(floor(input.worldPosition.xy * 0.78));
    const float fine = Hash21(floor(input.worldPosition.xy * 3.35 + coarse * 17.0));
    const float breakup = smoothstep(0.18, 0.96, coarse * 0.58 + fine * 0.42);
    const float radial = length(input.effectUv);
    const float splatMask = 1.0 - smoothstep(0.48, 1.0, radial);
    const float translucentAlpha = alpha * splatMask * lerp(0.66, 1.0, breakup);
    return float4(
        lerp(litHull, unlitFoamSpray, translucentEffect),
        lerp(alpha, translucentAlpha, translucentEffect));
}
