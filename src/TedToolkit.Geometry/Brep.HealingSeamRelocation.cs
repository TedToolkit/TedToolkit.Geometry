// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p1.rs::move_seam and heal/heal_data/p3.rs::fix_move_seam.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The seam findings and relocation outcome on one face.</summary>
/// <param name="Face">The face ID in the input body.</param>
/// <param name="Before">The findings that queued the face.</param>
/// <param name="After">The findings on the published snapshot.</param>
/// <param name="Moved">The axes whose natural seams moved out of the face.</param>
public readonly record struct BrepFaceSeamRelocation(BrepFaceId Face, BrepFaceSeamCheck Before,
    BrepFaceSeamCheck After, SurfaceSeamDirections Moved);

/// <summary>The resulting snapshot and all attempted seam relocations.</summary>
/// <param name="Body">The body with any verified seam relocations.</param>
/// <param name="Attempts">Attempts in the healer's reverse problem-list order.</param>
public sealed record BrepSeamRelocationResult(Brep Body, ImmutableArray<BrepFaceSeamRelocation> Attempts);

public sealed partial class Brep
{
    /// <summary>Moves problematic seams of an eligible face into unused parts of its periodic chart.</summary>
    /// <param name="face">The face in the input snapshot.</param>
    /// <param name="body">The verified replacement snapshot on success, or this snapshot.</param>
    /// <param name="moved">The directions in which the seam moved.</param>
    /// <param name="cancellationToken">Cancels sampling, chart reconstruction, or verification.</param>
    /// <returns>True when at least one seam moved and the retained trims still lift to the same spatial boundary.</returns>
    /// <remarks>This operation uses the healer's crossed and missing seam eligibility rules.
    /// It preserves topology and requires a free arc on each moved axis of an exact spline chart.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRelocateFaceSeams(BrepFaceId face, out Brep body, out SurfaceSeamDirections moved,
        CancellationToken cancellationToken = default) =>
        TryRelocateFaceSeams(face, CheckHealingSeams(face, cancellationToken),
            out body, out moved, out _, cancellationToken);

    /// <summary>Attempts to move the seams of all initially affected faces into unused chart intervals.</summary>
    /// <param name="cancellationToken">Cancels detection or chart edits.</param>
    /// <returns>The edited snapshot and the before and after findings in attempt order.</returns>
    /// <remarks>Faces queued as missing come first, followed by crossed and near-miss faces. Each face is
    /// queued once. The queue is then walked in reverse, with one independent edit per face.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSeamRelocationResult RelocateProblemFaceSeams(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var pending = new List<(BrepFaceId Face, BrepFaceSeamCheck Check, int Group)>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var check = CheckHealingSeams(id, cancellationToken);
            if ((check.Missing | check.Crossed | check.NearMiss) != SurfaceSeamDirections.None)
                pending.Add((id, check, check.Missing != 0 ? 0 : check.Crossed != 0 ? 1 : 2));
        }
        var result = this;
        var attempts = ImmutableArray.CreateBuilder<BrepFaceSeamRelocation>(pending.Count);
        foreach (var (face, before, _) in pending.OrderByDescending(item => item.Group).ThenByDescending(item => item.Face.Index))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (result.TryRelocateFaceSeams(face, before, out var relocated, out var moved, out var after, cancellationToken))
                result = relocated;
            attempts.Add(new(face, before, after, moved));
        }
        return new(result, attempts.MoveToImmutable());
    }

    private BrepFaceSeamCheck CheckHealingSeams(BrepFaceId id, CancellationToken token)
    {
        var check = CheckFaceSeams(id, cancellationToken: token);
        var unclear = check.Crossed & ~check.Missing;
        if (unclear == SurfaceSeamDirections.None)
            return check;
        var face = GetFace(id);
        try
        {
            // A stored trim can jump from one chart copy to another. The spatial
            // crossing is still visible, but the UV point test needs the lifted loop.
            if (face.Surface.ActiveSurfaceBounds == face.NurbsForm.ActiveSurfaceBounds &&
                TryLiftPeriodicFaceLoops(id, face, out var lifted, token, ReadRelocationPeriodicAxes(face.NurbsForm)) &&
                !ReferenceEquals(lifted, this))
            {
                var continued = lifted.CheckFaceSeams(id, cancellationToken: token);
                return check with { Missing = check.Missing | (continued.Missing & unclear) };
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            // Keep the spatial diagnosis when the lifted loop cannot be measured.
        }
        return check;
    }

    private bool TryRelocateFaceSeams(BrepFaceId id, BrepFaceSeamCheck check, out Brep body,
        out SurfaceSeamDirections moved, out BrepFaceSeamCheck after, CancellationToken token)
    {
        body = this;
        moved = SurfaceSeamDirections.None;
        after = check;
        var requested = (check.Crossed | check.NearMiss) & ~check.Unmeasured;
        var face = GetFace(id);
        var source = face.NurbsForm;
        var original = source.ActiveSurfaceBounds;
        if ((check.Crossed | check.Missing) == SurfaceSeamDirections.None || requested == SurfaceSeamDirections.None ||
            face.Plane is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.Surface.ActiveSurfaceBounds != original || face.Loops.IsEmpty)
            return false;

        try
        {
            var rotated = source;
            var relocated = SurfaceSeamDirections.None;
            var periodic = ReadRelocationPeriodicAxes(source);
            if (!TryLiftPeriodicFaceLoops(id, face, out var lifted, token, periodic))
                return false;

            if ((requested & SurfaceSeamDirections.U) != 0 &&
                lifted.ChooseRelocatedSeam(face, original.U, source.KnotsU, fixedU: true, token) is { } u &&
                rotated.MoveClosedUSeam(u) is { } newU)
            {
                rotated = newU;
                relocated |= SurfaceSeamDirections.U;
            }
            if ((requested & SurfaceSeamDirections.V) != 0 &&
                lifted.ChooseRelocatedSeam(face, original.V, source.KnotsV, fixedU: false, token) is { } v &&
                rotated.SwapUV().MoveClosedUSeam(v) is { } newV)
            {
                rotated = newV.SwapUV();
                relocated |= SurfaceSeamDirections.V;
            }
            if (relocated == SurfaceSeamDirections.None ||
                lifted.TryPublishRelocatedSeams(id, face, rotated, original, periodic, token) is not { } candidate)
                return false;
            var verified = candidate.CheckFaceSeams(id, cancellationToken: token);
            if (((verified.Crossed | verified.Missing | verified.NearMiss | verified.Unmeasured) & relocated) != 0)
                return false;
            body = candidate;
            moved = relocated;
            after = verified;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static SurfaceSeamDirections ReadRelocationPeriodicAxes(BSplineSurface surface) =>
        (surface.IsPeriodic(SurfaceParameterAxis.U) ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
        (surface.IsPeriodic(SurfaceParameterAxis.V) ? SurfaceSeamDirections.V : SurfaceSeamDirections.None);

    private double? ChooseRelocatedSeam(BrepFace face, ParameterInterval domain, ReadOnlySpan<double> knots,
        bool fixedU, CancellationToken token)
    {
        const int sampleCount = 6;
        var occupied = PeriodicParameterInterval.Empty(domain.Length);
        double? previous = null;
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                token.ThrowIfCancellationRequested();
                var trim = ReadDirectedLoopTrim(loop, i, face.FirstSideIsReversed);
                var curve = trim.ParameterCurve;
                var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                for (var k = 0; k <= sampleCount; k++)
                {
                    var along = (trim.IsReversed ? sampleCount - k : k) / (double)sampleCount;
                    var at = curve.Evaluate(interval.Evaluate(along), along == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                    var scalar = fixedU ? at.X : at.Y;
                    var current = PeriodicParameterMath.WrapInto(scalar, domain) - domain.Min;
                    if (previous is not { } last)
                        occupied = new(current, current, domain.Length);
                    else
                    {
                        var lo = Math.Min(current, last);
                        var hi = Math.Max(current, last);
                        var forward = hi - lo < domain.Length - (hi - lo);
                        if (occupied.TryIncludeInterval(lo, hi, forward, out var next))
                            occupied = next;
                        if (occupied.IsFullPeriod)
                            return null;
                    }
                    previous = current;
                }
            }
        }
        if (occupied.IsEmpty || occupied.IsPoint)
            return null;

        var parameter = occupied.Complement().Midpoint + domain.Min;
        var clearance = domain.Length / 10;
        var best = double.PositiveInfinity;
        var snapped = parameter;
        foreach (var knot in knots)
        {
            if (!domain.Contains(knot) || Math.Abs(knot - parameter) >= best)
                continue;
            var window = new PeriodicParameterInterval(
                PeriodicParameterMath.WrapInto(knot - clearance, domain) - domain.Min,
                PeriodicParameterMath.WrapInto(knot + clearance, domain) - domain.Min, domain.Length);
            if (occupied.IsDisjointFrom(window))
            {
                best = Math.Abs(knot - parameter);
                snapped = knot;
            }
        }
        return domain.Min < snapped && snapped < domain.Max ? snapped : null;
    }

    private Brep? TryPublishRelocatedSeams(BrepFaceId id, BrepFace source, BSplineSurface surface, Bounds2d oldDomain,
        SurfaceSeamDirections periodic, CancellationToken token)
    {
        var domain = surface.ActiveSurfaceBounds;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var hull = Bounds2d.Empty;
        foreach (var loopId in source.Loops)
        {
            token.ThrowIfCancellationRequested();
            var loop = GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var curve = loop.GetTrim(i).ParameterCurve;
                if (BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is not { } spline)
                    return null;
                foreach (var point in spline.ControlPoints)
                    hull = hull.Include(new(point.X, point.Y));
            }
        }
        if (!hull.IsValid)
            return null;
        var shift = new Vector2d(
            (periodic & SurfaceSeamDirections.U) == 0 ? 0 : Math.Round((domain.U.Midpoint - hull.U.Midpoint) / oldDomain.Width) * oldDomain.Width,
            (periodic & SurfaceSeamDirections.V) == 0 ? 0 : Math.Round((domain.V.Midpoint - hull.V.Midpoint) / oldDomain.Height) * oldDomain.Height);
        if (!domain.U.Contains(hull.Min.X + shift.X, resolution) || !domain.U.Contains(hull.Max.X + shift.X, resolution) ||
            !domain.V.Contains(hull.Min.Y + shift.Y, resolution) || !domain.V.Contains(hull.Max.Y + shift.Y, resolution))
            return null;
        var loops = (BrepLoop[])_loops.Clone();
        if (shift != default)
            foreach (var loopId in source.Loops)
            {
                token.ThrowIfCancellationRequested();
                var old = GetLoop(loopId);
                if (old.Vertex.HasValue)
                    continue;
                if (_faces.Where((_, index) => index != id.Index).Any(face => face.Loops.Contains(loopId)))
                    return null;
                var trims = new BrepTrim[old.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = old.GetTrim(i);
                    var curve = trim.ParameterCurve;
                    var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                    var spline = BrepCurveGeometry.ReadExactAffineSpline(curve, range)!;
                    trims[i] = trim with { ParameterCurve = TranslateUvSpline(spline.Reparameterize(range), shift) };
                }
                loops[loopId.Index] = new(trims);
            }
        var faces = (BrepFace[])_faces.Clone();
        faces[id.Index] = new BrepFace(surface, source.Loops.ToArray(), source.FirstSideIsReversed, source.MassAttribute,
            source.ModeledDomain.HasValue ? domain : null, source.SurfaceLabel).WithTolerance(source.Tolerance);
        var candidate = new Brep(_vertices, _edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return candidate.CertifyFaceTrimLifts(faces[id.Index], Math.Max(Tolerance, FaceSeamNearMiss), token, requireExact: true)
            ? candidate : null;
    }
}
