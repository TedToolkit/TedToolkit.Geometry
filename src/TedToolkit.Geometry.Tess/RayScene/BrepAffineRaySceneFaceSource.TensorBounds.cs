// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/ray/face.rs::tensor_bounds and solidcore-nurbs/src/clamped.rs::validate.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private const int MaximumTensorControls = 16_384;
    private const int MaximumTensorDegree = 16;
    private const int MaximumTensorKnots = MaximumTensorControls + MaximumTensorDegree + 1;

    private static SurfaceRecord? ReadTensorForm(BrepRecord record, BrepFaceId id, out FaceDomainRecord domain,
        out SplineSurfaceRecord? projected)
    {
        domain = default;
        projected = null;
        if (record.Faces.IsDefault || (uint)id.Index >= (uint)record.Faces.Length ||
            record.Faces[id.Index] is not { Plane: null, ProceduralBlend: null, ModeledDomain: { } extent } face ||
            !double.IsFinite(extent.UStart) || !double.IsFinite(extent.UEnd) || !(extent.UStart < extent.UEnd) ||
            !double.IsFinite(extent.VStart) || !double.IsFinite(extent.VEnd) || !(extent.VStart < extent.VEnd))
            return null;

        domain = extent;
        var form = BrepConverter.ReadNativeRaySpline(record, id.Index);
        if (form is null && face is
            {
                ExactRoundDefinition: null, ScrewSweep: null, NativeScrewSweepProvenance: null, Draft: null,
                Surface: { } surface,
            })
        {
            if (face.SurfaceLabel is null && surface.Weights.IsDefaultOrEmpty)
                form = surface;
            else if (face.NativeRationalForm is { } retained && face.SurfaceLabel is null or CylinderSurfaceRecord or
                ConeSurfaceRecord or SphereSurfaceRecord or TorusSurfaceRecord or PlacedRevolutionSurfaceRecord or BallPatchSurfaceRecord)
            {
                form = retained;
                projected = surface;
            }
        }

        return form;
    }

    private static BrepRayFaceStatus ReadTensorBounds(BrepRecord record, BrepFaceId id, ref ulong work,
        out BrepRaySceneBounds bounds)
    {
        bounds = default;
        var form = ReadTensorForm(record, id, out var domain, out var projected);
        var status = form switch
        {
            HomogeneousSplineSurfaceRecord raw => ReadTensorHull(raw.Controls, raw.KnotsU, raw.DegreeU, raw.KnotsV, raw.DegreeV,
                domain, ReadHomogeneousTensorControl, ref work, out bounds),
            SplineSurfaceRecord { Weights.IsDefaultOrEmpty: true } raw => ReadTensorHull(raw.Controls, raw.KnotsU, raw.DegreeU,
                raw.KnotsV, raw.DegreeV, domain, EnclosedPoint.At, ref work, out bounds),
            _ => BrepRayFaceStatus.Refused,
        };
        // Compare only after the native size, knot and hull charges have bounded the work.
        // A stale grid cannot rule out material on the current surface.
        if (status == BrepRayFaceStatus.Qualified && projected is not null &&
            form is HomogeneousSplineSurfaceRecord rational && !BrepConverter.MatchesNativeProjection(rational, projected))
        {
            bounds = default;
            return BrepRayFaceStatus.Refused;
        }
        return status;
    }

    private static BrepRayFaceStatus ReadTensorShape<T>(ImmutableArray<T> controls, ImmutableArray<double> knotsU, int degreeU,
        ImmutableArray<double> knotsV, int degreeV, ref ulong work)
    {
        if (controls.IsDefaultOrEmpty || controls.Length > MaximumTensorControls || knotsU.IsDefault || knotsV.IsDefault)
            return BrepRayFaceStatus.Refused;

        // The portable grid is flattened U then V; an invalid flattened shape has no native row subdivision.
        var countU = (long)knotsU.Length - degreeU - 1;
        var countV = (long)knotsV.Length - degreeV - 1;
        if (countU < 1 || countV < 1 || countU > controls.Length || countV > controls.Length ||
            countU * countV != controls.Length)
            return BrepRayFaceStatus.Refused;
        return BrepRaySceneWork.TrySpend(ref work, (ulong)controls.Length * 4)
            ? BrepRayFaceStatus.Qualified : BrepRayFaceStatus.WorkExhausted;
    }

    private static BrepRayFaceStatus ReadTensorAxes(ImmutableArray<double> knotsU, int degreeU,
        ImmutableArray<double> knotsV, int degreeV, FaceDomainRecord? boundsDomain, ref ulong work)
    {
        // Bounds check each domain immediately. Lazy chart preparation validates both axes
        // first and checks each domain when extracting that axis's spans.
        var status = ReadTensorAxis(knotsU.AsSpan(), knotsU.Length - degreeU - 1, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        if (boundsDomain is { } u && (u.UStart < knotsU[0] || u.UEnd > knotsU[^1]))
            return BrepRayFaceStatus.Refused;
        status = ReadTensorAxis(knotsV.AsSpan(), knotsV.Length - degreeV - 1, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        return boundsDomain is { } v && (v.VStart < knotsV[0] || v.VEnd > knotsV[^1])
            ? BrepRayFaceStatus.Refused : BrepRayFaceStatus.Qualified;
    }

    private static BrepRayFaceStatus ReadTensorHull<T>(ImmutableArray<T> controls, ImmutableArray<double> knotsU, int degreeU,
        ImmutableArray<double> knotsV, int degreeV, FaceDomainRecord domain, Func<T, EnclosedPoint> read, ref ulong work,
        out BrepRaySceneBounds bounds)
    {
        bounds = default;
        var status = ReadTensorShape(controls, knotsU, degreeU, knotsV, degreeV, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        status = ReadTensorAxes(knotsU, degreeU, knotsV, degreeV, domain, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        if (!BrepRaySceneWork.TrySpend(ref work, (ulong)controls.Length * 8))
            return BrepRayFaceStatus.WorkExhausted;

        EnclosedPoint? hull = null;
        foreach (var control in controls)
        {
            var point = read(control);
            if (!point.IsFinite)
                return BrepRayFaceStatus.Refused;
            hull = hull is { } previous ? previous.Hull(point) : point;
        }
        if (hull is not { } extent)
            return BrepRayFaceStatus.Refused;

        bounds = new(extent.X.Scene, extent.Y.Scene, extent.Z.Scene);
        return BrepRayFaceStatus.Qualified;
    }

    private static BrepRayFaceStatus ReadTensorAxis(ReadOnlySpan<double> knots, int count, ref ulong work)
    {
        if (knots.Length > MaximumTensorKnots)
            return BrepRayFaceStatus.Refused;
        if (!BrepRaySceneWork.TrySpend(ref work, (ulong)knots.Length))
            return BrepRayFaceStatus.WorkExhausted;
        var degree = knots.Length - count - 1;
        if (degree is < 1 or > MaximumTensorDegree || count <= degree)
            return BrepRayFaceStatus.Refused;

        var low = knots[degree];
        var high = knots[count];
        if (!(low < high))
            return BrepRayFaceStatus.Refused;
        var previous = double.NegativeInfinity;
        var repeats = 0;
        for (var index = 0; index < knots.Length; index++)
        {
            var knot = knots[index];
            if (!double.IsFinite(knot) || knot < previous ||
                (index <= degree && knot != low) || (index >= count && knot != high))
                return BrepRayFaceStatus.Refused;
            repeats = knot == previous ? repeats + 1 : 1;
            if (repeats > degree + (knot == low || knot == high ? 1 : 0))
                return BrepRayFaceStatus.Refused;
            previous = knot;
        }
        return BrepRayFaceStatus.Qualified;
    }

    private static EnclosedPoint ReadHomogeneousTensorControl(HomogeneousCoordinate3 point)
    {
        if (!(point.Weight > 0) || !double.IsNormal(point.Weight))
            return new(I.Whole, I.Whole, I.Whole);
        var weight = I.Point(point.Weight);
        return new(I.Point(point.Numerator.X) / weight, I.Point(point.Numerator.Y) / weight, I.Point(point.Numerator.Z) / weight);
    }
}
