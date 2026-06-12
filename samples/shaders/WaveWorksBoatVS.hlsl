struct VS_INPUT
{
    float3 position : POSITION;
    float3 normal : NORMAL;
    float4 color : COLOR;
    float2 effectUv : TEXCOORD;
};

struct VS_OUTPUT
{
    float4 clipPosition : SV_Position;
    float3 normal : TEXCOORD0;
    float4 color : TEXCOORD1;
    float3 worldPosition : TEXCOORD2;
    float2 effectUv : TEXCOORD3;
};

cbuffer BOAT_VS_CBUFFER : register(b0)
{
    float4x4 g_worldToClip;
};

VS_OUTPUT main(VS_INPUT input)
{
    VS_OUTPUT output;
    output.clipPosition = mul(g_worldToClip, float4(input.position, 1.0));
    output.normal = normalize(input.normal);
    output.color = input.color;
    output.worldPosition = input.position;
    output.effectUv = input.effectUv;
    return output;
}
