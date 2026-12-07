// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/cancel.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An offset face and the source identity carried by its construction.</summary>
/// <param name="Side">The oriented construction side of the offset face.</param>
/// <param name="SourceFace">The source identity. Fragments of the same source use the same identity.</param>
public readonly record struct PlanarOffsetPatch(BrepFaceUse Side, BrepFaceId SourceFace);

public sealed partial class Brep
{
    /// <summary>Cancels shared material between independent offset patches on coincident, oppositely oriented planes.</summary>
    /// <param name="patches">Distinct offset faces in pair processing order, with their construction sides and source identities.</param>
    /// <param name="tolerance">The modeling distance from 10⁻⁹ through 1, or null to use the body's tolerance.</param>
    /// <param name="cancellationToken">Cancels pair processing and construction.</param>
    /// <returns>The remaining independent sheets and their source identities in output face order.</returns>
    /// <remarks>Both differences read the pair's current regions. Later pairs read the updated remainders.
    /// A gap must be within arithmetic roundoff and strictly below twice the modeling distance.
    /// Faces with the same source identity, nonplanar faces, and faces with only boundary contact pass through.
    /// Each surviving fragment retains its source's signed orientation and face mass attribute.</remarks>
    /// <exception cref="ArgumentException">A patch face is repeated or has an invalid identity.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside the range of planar profile construction.</exception>
    /// <exception cref="NotSupportedException">A required planar boundary cannot be read or rebuilt.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (Brep Body, ImmutableArray<BrepFaceId> SourceFaces) CancelOppositePlanarPatches(ReadOnlySpan<PlanarOffsetPatch> patches,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var zone = tolerance ?? Tolerance;
        if (!(zone is >= 1e-9 and <= 1))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var seen = new bool[_faces.Length];
        var keep = new bool[_faces.Length];
        var states = new OffsetPatchState[patches.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var patch = patches[i];
            var faceIndex = patch.Side.Face.Index;
            if ((uint)faceIndex >= (uint)_faces.Length || seen[faceIndex] || patch.SourceFace.Index < 0)
                throw new ArgumentException("Supply distinct offset faces with valid source identities.", nameof(patches));
            seen[faceIndex] = true;
            keep[faceIndex] = true;
            var piece = BrepStitcher.KeepFaces(this, keep, out _, out _, keepWires: false);
            keep[faceIndex] = false;
            var face = _faces[faceIndex];
            var frame = ReadOffsetPatchFrame(face);
            var normal = frame?.ZAxis ?? default;
            if (patch.Side.IsReversed)
                normal = normal.Scale(-1);
            states[i] = new(OrientOffsetSheet(piece, [patch.Side.IsReversed], face.MassAttribute, zone), frame,
                normal, patch.SourceFace, face.MassAttribute);
        }

        for (var i = 0; i < states.Length - 1; i++)
            for (var j = i + 1; j < states.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var left = states[i];
                var right = states[j];
                if (left.Source == right.Source || left.Body.Faces.IsEmpty || right.Body.Faces.IsEmpty ||
                    left.Frame is not { } a || right.Frame is not { } b ||
                    !OffsetPlanesCoincide(a.Origin, left.Normal, b.Origin, right.Normal, zone))
                    continue;
                CancelOffsetPair(left, right, a, b, zone, cancellationToken);
            }

        var remaining = states.Where(static state => !state.Body.Faces.IsEmpty).ToArray();
        var body = remaining.Length == 0 ? CreateEmptyBody(zone) : BrepStitcher.Compose(Array.ConvertAll(remaining, static s => s.Body));
        return (body, [.. remaining.SelectMany(static state => Enumerable.Repeat(state.Source, state.Body.Faces.Length))]);
    }

    private static void CancelOffsetPair(OffsetPatchState left, OffsetPatchState right, Frame3d a, Frame3d b,
        double tolerance, CancellationToken cancellationToken)
    {
        var recenter = a.Origin.OffsetFrom(default).Scale(-1);
        var chart = a.Translate(recenter);
        var first = left.Body.Translate(recenter).ReadPlanarSheetProfiles(chart, tolerance, cancellationToken).Regions;
        var second = right.Body.Translate(recenter).ReadPlanarSheetProfiles(chart, tolerance, cancellationToken).Regions;
        if (PlanarProfileBoolean.Combine(first.AsSpan(), second.AsSpan(), PlanarBooleanOperation.Intersection, tolerance, cancellationToken).IsEmpty)
            return;

        var leftRemainder = PlanarProfileBoolean.Combine(first.AsSpan(), second.AsSpan(), PlanarBooleanOperation.Difference,
            tolerance, cancellationToken);
        var rightRemainder = PlanarProfileBoolean.Combine(second.AsSpan(), first.AsSpan(), PlanarBooleanOperation.Difference,
            tolerance, cancellationToken);
        var signedGap = b.Origin.OffsetFrom(a.Origin).Dot(a.ZAxis);
        var rightChart = a.Translate(a.ZAxis.Scale(signedGap));
        left.Body = BuildOffsetRemainder(left, leftRemainder, a, tolerance, cancellationToken);
        right.Body = BuildOffsetRemainder(right, rightRemainder, rightChart, tolerance, cancellationToken);
    }

    private static Brep BuildOffsetRemainder(OffsetPatchState state, ImmutableArray<PlanarProfileRegion> regions,
        Frame3d frame, double tolerance, CancellationToken cancellationToken)
    {
        if (regions.IsEmpty)
            return CreateEmptyBody(tolerance);
        var placement = frame.Origin.OffsetFrom(default);
        var chart = frame.Translate(placement.Scale(-1));
        var pieces = new Brep[regions.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = regions[i];
            var curves = region.Holes.Prepend(region.Outer).SelectMany(loop => loop.Segments).Select(segment =>
            {
                var placed = PlanarProfilePlacement.Lift(segment, chart);
                return placed.Curve is Circle3d circle ? new CircularArc3d(circle, placed.Interval.Min, placed.Interval.Max) : placed.Curve;
            }).ToArray();
            var sheet = BrepPrimitives.CreatePlanarFaces(curves, tolerance, cancellationToken).Translate(placement);
            var sides = Array.ConvertAll(sheet._faces, face => GetPlanarNormal(face).Dot(state.Normal) < 0);
            pieces[i] = OrientOffsetSheet(sheet, sides, state.Attribute, tolerance);
        }
        return BrepStitcher.Compose(pieces);
    }

    private static Brep OrientOffsetSheet(Brep sheet, ReadOnlySpan<bool> sides, BrepFaceMassAttribute? attribute, double tolerance)
    {
        var faces = new BrepFace[sheet._faces.Length];
        var shells = new BrepShell[faces.Length];
        var shellIds = new BrepShellId[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var face = sheet._faces[i];
            faces[i] = face.WithLoops(face.Loops.ToArray(), sides[i]).WithMassAttribute(attribute);
            shells[i] = new(new(0), [new(new(i), sides[i]), new(new(i), !sides[i])]);
            shellIds[i] = new(i);
        }
        return new(sheet._vertices, sheet._edges, sheet._loops, faces, shells, [new(true, shellIds)], tolerance);
    }

    private static Frame3d? ReadOffsetPatchFrame(BrepFace face)
    {
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null)
            return null;
        if (face.Plane is { } plane && Frame3d.TryCreate(plane.Origin, plane.AxisU, plane.AxisV, out var frame))
            return frame;
        return AffineSurfaceChart.TryCreate(face.Surface, out var chart) ? chart.Frame : null;
    }

    private static bool OffsetPlanesCoincide(Point3d first, Vector3d normal, Point3d second, Vector3d otherNormal, double tolerance)
    {
        if (normal != otherNormal.Scale(-1))
            return false;
        var magnitude = Math.Abs(normal.X) * (Math.Abs(first.X) + Math.Abs(second.X)) +
            Math.Abs(normal.Y) * (Math.Abs(first.Y) + Math.Abs(second.Y)) +
            Math.Abs(normal.Z) * (Math.Abs(first.Z) + Math.Abs(second.Z));
        var gap = Math.Abs(second.OffsetFrom(first).Dot(normal));
        const double unitRoundoff = 1.1102230246251565e-16;
        const double gamma = 32 * unitRoundoff / (1 - 32 * unitRoundoff);
        return double.IsFinite(magnitude) && gap <= gamma * magnitude && gap < 2 * tolerance;
    }

    private sealed class OffsetPatchState(Brep body, Frame3d? frame, Vector3d normal, BrepFaceId source, BrepFaceMassAttribute? attribute)
    {
        internal Brep Body { get; set; } = body;
        internal Frame3d? Frame { get; } = frame;
        internal Vector3d Normal { get; } = normal;
        internal BrepFaceId Source { get; } = source;
        internal BrepFaceMassAttribute? Attribute { get; } = attribute;
    }
}
