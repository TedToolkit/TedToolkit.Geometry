// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiBrepComputeMassProperties and the volume moments of SmFace::ComputePreciseProperties in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Area, enclosed volume, and uniform-density mass properties of a manifold body.</summary>
/// <param name="SurfaceArea">The area of the material boundary in square model units.</param>
/// <param name="Volume">The enclosed material volume in cubic model units.</param>
/// <param name="Mass">The product of the enclosed volume and density.</param>
/// <param name="Centroid">The mass centroid in world coordinates.</param>
/// <param name="MomentsOfInertia">The moments about world-parallel X, Y, and Z axes through the origin.</param>
/// <param name="ProductsOfInertia">The signed integrals of YZ, ZX, and XY relative to the origin.</param>
/// <param name="Origin">The common reference point for the inertia and products.</param>
public readonly record struct BrepMassProperties(double SurfaceArea, double Volume, double Mass, Point3d Centroid,
    Vector3d MomentsOfInertia, Vector3d ProductsOfInertia, Point3d Origin);

public sealed partial class Brep
{
    private const int MassPropertyComponents = 11;
    private const double MinimumMassPropertyMeasure = 1e-12;

    /// <summary>Calculates uniform-density mass properties about a finite reference origin.</summary>
    /// <param name="density">The finite mass per cubic model unit, at least 1e-12.</param>
    /// <param name="origin">The world-space reference point for inertia and products.</param>
    /// <param name="properties">The measured properties on success, or default.</param>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>Whether the body is a closed manifold free of entity mass attributes, with volume and mass each at least 1e-12.</returns>
    /// <remarks>The centroid is independent of the reference origin. The integration uses centered coordinates
    /// before shifting the inertia to the requested point.</remarks>
    /// <exception cref="ArgumentException">A coordinate of the reference origin is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The density or relative tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required integral or result cannot be resolved in double precision.</exception>
    public bool TryGetMassProperties(double density, Point3d origin, out BrepMassProperties properties,
        double relativeTolerance = 1e-6) =>
        TryGetMassPropertiesCore(density, origin, out properties, relativeTolerance, default);

    /// <summary>Calculates mass properties with a shared work limit across both integration passes.</summary>
    /// <param name="density">The finite mass per unit volume, at least 1e-12.</param>
    /// <param name="origin">The finite reference point for inertia and products.</param>
    /// <param name="properties">The measured properties on success, or default.</param>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <param name="work">Counts integration polls and attempted turned passes, including on a stop.</param>
    /// <param name="cancellationToken">Cancels face integration, including the optional turned pass.</param>
    /// <returns>Whether a closed manifold without mass attributes has measurable volume and mass.</returns>
    /// <exception cref="ArgumentNullException">The work counter is null.</exception>
    /// <exception cref="ArgumentException">A coordinate of the reference origin is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The density or relative tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required integral or result cannot be resolved in double precision.</exception>
    /// <exception cref="BrepMassWorkLimitException">An integration poll exceeded the caller's limit.</exception>
    /// <exception cref="OperationCanceledException">The caller requested cancellation.</exception>
    public bool TryGetMassProperties(double density, Point3d origin, out BrepMassProperties properties,
        double relativeTolerance, BrepMassWork work, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(work);
        return TryGetMassPropertiesCore(density, origin, out properties, relativeTolerance, new(work, cancellationToken));
    }

    private bool TryGetMassPropertiesCore(double density, Point3d origin, out BrepMassProperties properties,
        double relativeTolerance, MassWorkScope work)
    {
        properties = default;
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
        if (!(density >= MinimumMassPropertyMeasure && double.IsFinite(density)))
            throw new ArgumentOutOfRangeException(nameof(density));
        if (!origin.IsFinite)
            throw new ArgumentException("A finite reference origin is required.", nameof(origin));
        work.CancellationToken.ThrowIfCancellationRequested();
        if (HasMassAttributes() || !IsManifoldSolid)
            return false;

        Span<CompensatedSum> integrals = stackalloc CompensatedSum[MassPropertyComponents];
        integrals.Clear();
        var bounds = IntegrateMaterialBoundary(relativeTolerance, FaceIntegral.MassProperties, integrals, work);
        if (bounds.IsInitial || bounds.MaximumLength == 0)
            return false;

        var scale = ScaledNumber.From(bounds.MaximumLength);
        var scaleSquared = scale.Multiply(scale);
        var volumeScale = scaleSquared.Multiply(scale);
        var normalizedVolume = integrals[1].Value;
        var volume = ScaledNumber.From(normalizedVolume).Multiply(volumeScale).ToDouble();
        var massScale = volumeScale.Multiply(ScaledNumber.From(density));
        var mass = ScaledNumber.From(normalizedVolume).Multiply(massScale);
        var massValue = mass.ToDouble();
        if (!double.IsFinite(volume) || !double.IsFinite(massValue))
            throw new ArithmeticException("The body volume or mass exceeds the finite double-precision range.");
        if (volume < MinimumMassPropertyMeasure || massValue < MinimumMassPropertyMeasure)
            return false;

        var area = ScaledNumber.From(integrals[0].Value).Multiply(scaleSquared).ToDouble();
        var center = bounds.Min.Midpoint(bounds.Max);
        var first = new Vector3d(integrals[2].Value, integrals[3].Value, integrals[4].Value);
        var centroid = center.Along(first.Divide(normalizedVolume), bounds.MaximumLength);

        var firstScale = massScale.Multiply(scale);
        var secondScale = massScale.Multiply(scaleSquared);
        var fx = ScaledNumber.From(first.X).Multiply(firstScale);
        var fy = ScaledNumber.From(first.Y).Multiply(firstScale);
        var fz = ScaledNumber.From(first.Z).Multiply(firstScale);
        var dx = Difference(center.X, origin.X);
        var dy = Difference(center.Y, origin.Y);
        var dz = Difference(center.Z, origin.Z);
        var xx = Shift(integrals[5].Value, dx, dx, fx, fx);
        var yy = Shift(integrals[6].Value, dy, dy, fy, fy);
        var zz = Shift(integrals[7].Value, dz, dz, fz, fz);
        var moments = new Vector3d(yy.Add(zz).ToDouble(), zz.Add(xx).ToDouble(), xx.Add(yy).ToDouble());
        var products = new Vector3d(Shift(integrals[8].Value, dy, dz, fy, fz).ToDouble(),
            Shift(integrals[9].Value, dz, dx, fz, fx).ToDouble(), Shift(integrals[10].Value, dx, dy, fx, fy).ToDouble());
        if (!double.IsFinite(area) || !centroid.IsFinite || !moments.IsFinite || !products.IsFinite)
            throw new ArithmeticException("The mass properties exceed the finite double-precision range.");

        properties = new(area, volume, massValue, centroid, moments, products, origin);
        return true;

        static ScaledNumber Difference(double value, double reference) => ScaledNumber.From(value).Subtract(ScaledNumber.From(reference));

        ScaledNumber Shift(double centered, ScaledNumber a, ScaledNumber b, ScaledNumber firstA, ScaledNumber firstB) =>
            ScaledNumber.From(centered).Multiply(secondScale).Add(a.Multiply(firstB)).Add(b.Multiply(firstA))
                .Add(a.Multiply(b).Multiply(mass));
    }
}
