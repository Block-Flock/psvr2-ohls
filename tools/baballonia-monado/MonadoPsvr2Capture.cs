// Native PS VR2 image capture for Baballonia. No SteamVR, CAPI or x86 SIMD required.
// The camera producer is the opt-in PSVR2_GAZE_SHARE_PATH stream in Monado.
using System;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using Baballonia.SDK;
using Microsoft.Extensions.Logging;
using OpenCvSharp;
using Capture = Baballonia.SDK.Capture;

namespace MonadoPsvr2.Baballonia;

public sealed class MonadoPsvr2CaptureFactory(ILoggerFactory loggerFactory) : ICaptureFactory
{
    public Capture Create(string address) =>
        new MonadoPsvr2Capture(address, loggerFactory.CreateLogger<MonadoPsvr2Capture>());

    public bool CanConnect(string address) => MonadoPsvr2Capture.CanConnect(address);

    public string GetProviderName() => "Monado PS VR2 (native)";
}

public sealed class MonadoPsvr2Capture(string source, ILogger<MonadoPsvr2Capture> logger)
    : Capture(source, logger)
{
    private const int HeaderSize = 64;
    private const int RawFrameSize = 80256; // VI header (256) + 400x200 payload; eye provenance unverified
    private const int PixelOffset = 256;
    private const int Width = 400;
    private const int Height = 200;
    private const int PixelLength = Width * Height;
    private const int MinimumFileSize = HeaderSize + RawFrameSize;

    [DllImport("libc", EntryPoint = "geteuid")]
    private static extern uint GetEffectiveUserId();

    private CancellationTokenSource? _cts;
    private Task? _captureTask;

    internal static bool CanConnect(string address)
    {
        // Do not claim unrelated camera addresses when the fallback file exists.
        if (!string.IsNullOrEmpty(address) &&
            !address.Equals("psvr2", StringComparison.OrdinalIgnoreCase) &&
            !address.StartsWith("file://", StringComparison.OrdinalIgnoreCase) &&
            !Path.IsPathRooted(address))
            return false;

        try
        {
            var path = ResolvePath(address);
            // A short or device-special path is not a complete stream. Check length
            // before opening so camera devices are not opened by this provider.
            if (!File.Exists(path) || new FileInfo(path).Length < MinimumFileSize)
                return false;
            using var file = new FileStream(path, FileMode.Open, FileAccess.Read,
                FileShare.ReadWrite | FileShare.Delete);
            Span<byte> magic = stackalloc byte[8];
            return file.Read(magic) == magic.Length &&
                   magic.SequenceEqual("PSVR2GZ0"u8);
        }
        catch (Exception exception) when (exception is IOException or UnauthorizedAccessException or
                                           ArgumentException or NotSupportedException or UriFormatException)
        {
            return false;
        }
    }

    internal static string ResolvePath(string address)
    {
        if (address.StartsWith("file://", StringComparison.OrdinalIgnoreCase))
            return new Uri(address).LocalPath;
        if (Path.IsPathRooted(address))
            return address;

        var fromEnvironment = Environment.GetEnvironmentVariable("PSVR2_GAZE_SHARE_PATH");
        if (!string.IsNullOrWhiteSpace(fromEnvironment))
            return fromEnvironment;
        var runtimeDir = Environment.GetEnvironmentVariable("XDG_RUNTIME_DIR");
        if (string.IsNullOrWhiteSpace(runtimeDir))
            runtimeDir = OperatingSystem.IsLinux()
                ? "/run/user/" + GetEffectiveUserId().ToString(System.Globalization.CultureInfo.InvariantCulture)
                : throw new PlatformNotSupportedException("Set XDG_RUNTIME_DIR or PSVR2_GAZE_SHARE_PATH outside Linux.");
        return Path.Combine(runtimeDir, "psvr2-gaze.bin");
    }

    public override Task<bool> StartCapture()
    {
        if (_captureTask is { IsCompleted: false })
            return Task.FromResult(true);
        if (!File.Exists(ResolvePath(source)))
        {
            Logger.LogWarning("Native PS VR2 gaze stream not available. Enable PSVR2_GAZE_SHARE_PATH.");
            IsReady = false;
            return Task.FromResult(false);
        }
        _cts = new CancellationTokenSource();
        _captureTask = Task.Run(() => CaptureLoop(_cts.Token));
        IsReady = true;
        return Task.FromResult(true);
    }

    private async Task CaptureLoop(CancellationToken cancellationToken)
    {
        try
        {
            using var file = new FileStream(ResolvePath(source), FileMode.Open, FileAccess.Read,
                FileShare.ReadWrite | FileShare.Delete);
            if (file.Length < MinimumFileSize)
                throw new InvalidDataException("PS VR2 gaze mapping is too short");
            using var mapping = MemoryMappedFile.CreateFromFile(file, null, 0,
                MemoryMappedFileAccess.Read, HandleInheritability.None, false);
            using var view = mapping.CreateViewAccessor(0, MinimumFileSize, MemoryMappedFileAccess.Read);
            var magic = new byte[8];
            view.ReadArray(0, magic, 0, 8);
            if (System.Text.Encoding.ASCII.GetString(magic) != "PSVR2GZ0" ||
                view.ReadUInt32(8) != 1 ||
                view.ReadUInt32(12) != HeaderSize ||
                view.ReadUInt32(16) != Width ||
                view.ReadUInt32(20) != Height ||
                view.ReadUInt32(24) != RawFrameSize ||
                view.ReadUInt32(28) != PixelOffset)
                throw new InvalidDataException("Unsupported native PS VR2 gaze image header");

            ulong lastSequence = 0;
            var raw = new byte[RawFrameSize];
            while (!cancellationToken.IsCancellationRequested)
            {
                var sequence = view.ReadUInt64(32);
                if (sequence == 0 || (sequence & 1) != 0 || sequence == lastSequence)
                {
                    await Task.Delay(2, cancellationToken);
                    continue;
                }
                Thread.MemoryBarrier();
                view.ReadArray(HeaderSize, raw, 0, raw.Length);
                Thread.MemoryBarrier();
                if (view.ReadUInt64(32) != sequence || raw[0] != (byte)'V' || raw[1] != (byte)'I')
                    continue;

                lastSequence = sequence;
                using var mat = new Mat(Height, Width, MatType.CV_8UC1);
                Marshal.Copy(raw, PixelOffset, mat.Data, PixelLength);
                SetRawMat(mat.Clone()); // Baballonia owns the new Mat.
            }
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested) { }
        catch (Exception exception)
        {
            Logger.LogError(exception, "Native PS VR2 gaze capture stopped");
        }
        finally
        {
            IsReady = false;
        }
    }

    public override async Task<bool> StopCapture()
    {
        if (_cts != null)
        {
            _cts.Cancel();
            if (_captureTask != null)
                await _captureTask;
            _cts.Dispose();
            _cts = null;
            _captureTask = null;
        }
        IsReady = false;
        return true;
    }
}
