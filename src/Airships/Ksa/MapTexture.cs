using Brutal.ImGuiApi;
using Brutal.Numerics;
using Brutal.TextureApi;
using Brutal.TextureApi.Abstractions;
using Brutal.VulkanApi;
using Brutal.VulkanApi.Abstractions;
using KSA;
using RenderCore;

namespace Airships;

/// <summary>
/// An RGBA image the mod draws in ImGui, uploaded to the GPU the way KSA's own BiomeMapsExporter
/// does: a TextureAsset into a SimpleVkTexture, an image view, a sampler, and ImGui's Vulkan
/// backend's AddTexture. A replaced image may still be in a frame the GPU is drawing, so it is
/// released a few frames later (<see cref="Retire"/>).
/// </summary>
internal sealed class MapTexture : IDisposable
{
    private const int FramesInFlightMargin = 6;

    private readonly SimpleVkTexture _texture;
    private readonly VkImageView _view;
    private readonly VkSampler _sampler;
    public ImTextureRef Id { get; }

    private static readonly List<(MapTexture Texture, int Frames)> Retiring = new();

    public MapTexture(byte[] rgba, int width, int height, string name)
    {
        var renderer = Program.GetRenderer();
        GenericTexture generic = GenericTexture.Defaults.Uncompressed(TextureFormat.R8G8B8A8_UNorm, new int2(width, height));
        rgba.CopyTo(generic.Data);
        var asset = new TextureAsset(generic, name);
        using (StagingPool staging = renderer.Allocator.CreateStagingPool(renderer.Graphics, 1))
            _texture = new SimpleVkTexture(renderer.Allocator, staging, asset);
        var info = new VkImageViewCreateInfo
        {
            Image = _texture.VkImage,   // KSA 2026.11: was .Image
            ViewType = VkImageViewType._2D,
            Format = _texture.Format,
            Components = new VkComponentMapping
            {
                R = VkComponentSwizzle.R, G = VkComponentSwizzle.G, B = VkComponentSwizzle.B, A = VkComponentSwizzle.A
            },
            SubresourceRange = new VkImageSubresourceRange
            {
                AspectMask = VkImageAspectFlags.ColorBit, BaseMipLevel = 0, LevelCount = 1, BaseArrayLayer = 0, LayerCount = 1
            }
        };
        _view = renderer.Device.CreateImageView(in info, null);
        _sampler = renderer.Device.CreateSampler(Presets.Sampler.SamplerLinearClamped, null);
        Id = ImGuiBackend.Vulkan.AddTexture(_sampler, _view);
    }

    /// <summary>Releases this image once the GPU can no longer be drawing it.</summary>
    public void Retire() => Retiring.Add((this, 0));

    /// <summary>Once a frame: releases images retired long enough ago.</summary>
    public static void Tick()
    {
        for (int i = Retiring.Count - 1; i >= 0; i--)
        {
            (MapTexture t, int frames) = Retiring[i];
            if (frames < FramesInFlightMargin)
            {
                Retiring[i] = (t, frames + 1);
                continue;
            }
            t.Dispose();
            Retiring.RemoveAt(i);
        }
    }

    public void Dispose()
    {
        var renderer = Program.GetRenderer();
        ImGuiBackend.Vulkan.RemoveTexture(Id);
        renderer.Device.DestroyImageView(_view, null);
        renderer.Device.DestroySampler(_sampler, null);
        _texture.Dispose();
    }
}
