using HarmonyLib;
using KSA;
using KSA.Rendering.Lighting;

namespace Airships;

/// <summary>
/// Live tuning of KSA's sun shadows and ambient occlusion, for the bridge's "shadow" command. Built
/// to chase speckles and crawling stripes on the hull, which turned out not to be shadows at all:
/// the hull mesh's UVs had collapsed (blender/build_placeholders.py cylinder_uv). Left in for the
/// next rendering question; by default it changes nothing (NormalBiasCapM 0 is KSA's own cap).
///
/// What it found about KSA's shadows, still true:
/// KSA's sun shadows push each lookup out along the surface normal by Settings.NormalBias shadow-map
/// texels, but cap that push at Settings.NormalBiasWorldCap metres, and when the cap is left at 0
/// (the default) it becomes twice the texel size of the nearest cascade
/// (CascadedShadowMap: 2 * cascade[0].TexelWorldSize), which covers the first 2 m from the camera:
/// a couple of millimetres. That suits a rocket seen from a few metres. A 120 m hull seen from a few
/// hundred metres sits in the far cascades, whose texels are tens of centimetres, so the capped
/// push is a hundredth of what such a big part could need. NormalBiasCapM sets the cap in metres
/// (the game uploads the settings to the GPU each frame and rebuilds the shadow system when
/// graphics settings change, so it is set again whenever it differs). A 5 m cap, 20 texels and
/// constant and slope bias 5 made no visible difference to the hull (2026-10-06); nor did the
/// Hard, PCF or PCSS filter, ambient occlusion off, vessel shadows off or cloud shadows off.
/// </summary>
internal static class ShadowFix
{
    /// <summary>The normal-offset cap, m. 0 leaves KSA's own (two near-cascade texels).</summary>
    public static float NormalBiasCapM = 0.0f;

    private static readonly AccessTools.FieldRef<CascadedShadowSystem, CascadedShadowSystem.Settings> SettingsOf =
        AccessTools.FieldRefAccess<CascadedShadowSystem, CascadedShadowSystem.Settings>("_settings");

    /// <summary>Diagnosis overrides from the bridge, null leaving KSA's own: the sun-shadow filter, and ambient occlusion's strength.</summary>
    public static CascadedShadowSystem.Filter? FilterOverride;
    public static float? AoStrengthOverride;
    private static float _aoStock = float.NaN;

    /// <summary>Once a frame.</summary>
    public static void Apply()
    {
        if (double.IsNaN(_aoStock)) _aoStock = AmbientOcclusionRenderer.ShadowMultiplier;
        AmbientOcclusionRenderer.ShadowMultiplier = AoStrengthOverride ?? _aoStock;
        if (Program.Instance?.CascadedShadowSystem is not { } css) return;
        ref CascadedShadowSystem.Settings s = ref SettingsOf(css);
        if (s.NormalBiasWorldCap != NormalBiasCapM) s.NormalBiasWorldCap = NormalBiasCapM;
        if (FilterOverride is { } f) s.FilterMode = f;
    }

    /// <summary>The live figures, for the bridge.</summary>
    public static object Read()
    {
        if (Program.Instance?.CascadedShadowSystem is not { } css) return new { note = "no shadow system" };
        CascadedShadowSystem.Settings s = SettingsOf(css);
        return new
        {
            normal_bias_cap_m = s.NormalBiasWorldCap, normal_bias_texels = s.NormalBias, const_bias = s.ConstBias,
            slope_bias = s.SlopeBias, vk_depth_bias = s.VkDepthBias, vk_slope_bias = s.VkSlopeBias,
            max_shadow_distance_m = s.MaxShadowDistance, cascades = s.CascadeCount, filter = s.FilterMode.ToString(),
            ao_strength = AmbientOcclusionRenderer.ShadowMultiplier, ao_radius_m = AmbientOcclusionRenderer.Radius,
        };
    }

    /// <summary>Sets any of the figures given; NaN leaves one alone.</summary>
    public static void Set(double capM, double normalTexels, double constBias, double slopeBias)
    {
        if (!double.IsNaN(capM)) NormalBiasCapM = (float)Math.Max(0.0, capM);
        if (Program.Instance?.CascadedShadowSystem is not { } css) return;
        ref CascadedShadowSystem.Settings s = ref SettingsOf(css);
        if (!double.IsNaN(normalTexels)) s.NormalBias = (float)normalTexels;
        if (!double.IsNaN(constBias)) s.ConstBias = (float)constBias;
        if (!double.IsNaN(slopeBias)) s.SlopeBias = (float)slopeBias;
        Apply();
    }
}
