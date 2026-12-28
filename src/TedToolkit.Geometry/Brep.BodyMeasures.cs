// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiBrepComputeArea and SmApiBrepComputeVolume in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Sums the geometric areas of the faces in this snapshot.</summary>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>The total area in square model units. A body without faces has zero area.</returns>
    /// <remarks>Each face is counted once, including sheets and interfaces shared by material regions.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A face integral or the total area exceeds the available precision.</exception>
    public double GetSurfaceArea(double relativeTolerance = 1e-6)
    {
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
        var total = new CompensatedSum();
        foreach (var face in _faces)
            total.Add(new FaceIntegration(this, face, relativeTolerance, FaceIntegral.Area).MeasureArea().Area);
        var area = total.Value;
        if (!double.IsFinite(area))
            throw new ArithmeticException("The body area exceeds the finite double-precision range.");
        return area;
    }

    /// <summary>Measures the enclosed material volume and the contributions from entity mass attributes.</summary>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>The total oriented volume in cubic model units.</returns>
    /// <remarks>Shared material interfaces cancel. Bounded voids subtract by face orientation.
    /// A sheet, wire edge, or isolated vertex contributes volume when its mass attribute supplies a thickness or radius.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An integral or the volume exceeds the available precision.</exception>
    public double GetVolume(double relativeTolerance = 1e-6)
    {
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
        Span<CompensatedSum> total = stackalloc CompensatedSum[1];
        total.Clear();
        var bounds = IntegrateMaterialBoundary(relativeTolerance, FaceIntegral.Volume, total);
        var sum = SumAttributeVolumes(relativeTolerance);
        if (!bounds.IsInitial && bounds.MaximumLength > 0)
        {
            var scale = ScaledNumber.From(bounds.MaximumLength);
            sum = sum.Add(ScaledNumber.From(total[0].Value).Multiply(scale).Multiply(scale).Multiply(scale));
        }
        var volume = sum.ToDouble();
        if (!double.IsFinite(volume))
            throw new ArithmeticException("The body volume exceeds the finite double-precision range.");
        return volume;
    }

    // The same normalized volume flux determines the side of an imported closed shell.
    // Keep the sign independent of the shell's absolute scale and of material attributes.
    internal int GetShellVolumeSign(BrepShellId shell, double relativeTolerance = 1e-6) =>
        GetShellVolumeSign(GetShell(shell).Faces, relativeTolerance);

    internal int GetShellVolumeSign(ReadOnlySpan<BrepFaceUse> uses, double relativeTolerance = 1e-6)
    {
        var bounds = Bounds3d.Empty;
        foreach (var use in uses)
            bounds = bounds.Union(_faces[use.Face.Index].Surface.GetControlNetBounds());
        if (bounds.IsInitial || bounds.MaximumLength == 0)
            return 0;

        Span<double> contribution = stackalloc double[1];
        var flux = new CompensatedSum();
        foreach (var use in uses)
        {
            new FaceIntegration(this, _faces[use.Face.Index], relativeTolerance, FaceIntegral.Volume, bounds)
                .MeasureNormalized(contribution);
            flux.Add(use.IsReversed ? -contribution[0] : contribution[0]);
        }
        return double.IsFinite(flux.Value) ? Math.Sign(flux.Value) : 0;
    }

    private Bounds3d IntegrateMaterialBoundary(double relativeTolerance, FaceIntegral integral, Span<CompensatedSum> total,
        MassWorkScope work = default)
    {
        var signs = new int[_faces.Length];
        foreach (var region in _regions)
        {
            if (region.IsVoid)
                continue;
            foreach (var shell in region.Shells)
                foreach (var use in GetShell(shell).Faces)
                    // A face use points into its own region, so take the opposite orientation for flux.
                    signs[use.Face.Index] += use.IsReversed ? 1 : -1;
        }

        var bounds = Bounds3d.Empty;
        for (var i = 0; i < signs.Length; i++)
            if (signs[i] != 0)
                bounds = bounds.Union(_faces[i].Surface.GetControlNetBounds());
        if (bounds.IsInitial || bounds.MaximumLength == 0)
            return bounds;

        var spread = IntegrateMaterialBoundaryPass(relativeTolerance, integral, bounds, signs, total, work);
        var volumeComponent = integral == FaceIntegral.MassProperties ? 1 : 0;
        if (spread > MassCancellationFactor * Math.Abs(total[volumeComponent].Value) &&
            !HasMassAttributes() && !_shells.Any(shell => shell.Vertex.HasValue))
            TryIntegrateTurnedMass(relativeTolerance, integral, bounds, signs, total, work);
        return bounds;
    }

    private double IntegrateMaterialBoundaryPass(double relativeTolerance, FaceIntegral integral, Bounds3d bounds,
        ReadOnlySpan<int> signs, Span<CompensatedSum> total, MassWorkScope work)
    {
        Span<double> contributions = stackalloc double[total.Length];
        var measureArea = integral == FaceIntegral.MassProperties;
        var spread = new CompensatedSum();
        for (var i = 0; i < signs.Length; i++)
        {
            work.Poll();
            if (signs[i] == 0)
                continue;
            var magnitude = new FaceIntegration(this, _faces[i], relativeTolerance, integral, bounds, work: work)
                .MeasureNormalized(contributions);
            spread.Add(Math.Abs((double)signs[i]) * magnitude);
            if (measureArea)
                total[0].Add(Math.Abs(signs[i] * contributions[0]));
            for (var component = measureArea ? 1 : 0; component < total.Length; component++)
                total[component].Add(signs[i] * contributions[component]);
        }
        return spread.Value;
    }
}
