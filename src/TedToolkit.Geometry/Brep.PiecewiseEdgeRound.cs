// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the joined fillet, curvature-side region map, and material finish in session/piecewise.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundBoxEdgePiecewise(BrepEdgeRound round, double tolerance, CancellationToken token, out BrepFaceId fillet)
    {
        fillet = default;
        var featured = _faces.Length is 8 or 10 && _edges.Length <= 256 && _vertices.Length <= 256;
        if ((!featured && ((_faces.Length, _edges.Length, _vertices.Length) != (6, 12, 8) ||
                _faces.Any(f => f.Loops.Length != 1 || ReadJoinPlane(f) is null) || _edges.Any(e => !IsAffineBooleanEdge(e.Curve)))) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || _faces.Any(f => f.MassAttribute is not null) ||
            _edges.Any(e => e.MassAttribute is not null) ||
            _vertices.Any(v => v.MassAttribute is not null) || !(round.Radius > 64 * Math.Max(tolerance, Tolerance)) ||
            GetRadialEdgeUses(round.Edge) is not [var a, var b] || a.Face == b.Face ||
            !TryReadChamferFaceSides(a.Face, b.Face, out var first, out var second))
            return null;
        var guide = GetEdge(round.Edge);
        if (!IsAffineBooleanEdge(guide.Curve) || guide.StartVertex is not { } from || guide.EndVertex is not { } to || from == to ||
            !TryGetEdgeUseBinormal(a, guide.Interval.Midpoint, first, out var left, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(b, guide.Interval.Midpoint, second, out var right, projectWhenTrimMissing: true) ||
            Math.Abs(left.FaceNormal.Dot(right.FaceNormal)) > 1e-12 ||
            left.Binormal.Dot(right.FaceNormal) > -1 + 1e-12 || right.Binormal.Dot(left.FaceNormal) > -1 + 1e-12)
            return null;
        var p = GetVertex(from).Point;
        var q = GetVertex(to).Point;
        if (!q.OffsetFrom(p).TryGetLengthAndDirection(out var length, out var axis)) return null;
        var radius = round.Radius;
        var offset = left.Binormal.Add(right.Binormal).Scale(radius);
        if (!Frame3d.TryCreateFromStep(p.Along(offset, 1), axis, right.Binormal.Scale(-1), out var frame)) return null;
        try
        {
            token.ThrowIfCancellationRequested();
            if ((_faces.Length == 8 && !IsCircularFeatureClearOfBand(a, b, left, right, p, radius, tolerance, token)) ||
                (_faces.Length == 10 && !AreOpposingFootprintsClearOfRound(a, b, left, right, p, radius, tolerance, token)) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
            var w = Math.Sqrt(.5);
            var section = new BSplineSurface(1, 2,
                [p.Along(left.Binormal, radius), p, p.Along(right.Binormal, radius),
                 q.Along(left.Binormal, radius), q, q.Along(right.Binormal, radius)],
                [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, w, 1, 1, w, 1]);
            if (!section.LiesOnAnalyticSupport(new CylinderSurface3d(frame, radius))) return null;
            var sheet = BrepPrimitives.CreateSurfaceSheet(section, tolerance: tolerance);
            var current = this;
            var supports = new HashSet<BrepFaceId>();
            foreach (var edgeId in sheet.GetFaceEdgeIds(new(0)))
            {
                token.ThrowIfCancellationRequested();
                var edge = sheet.GetEdge(edgeId);
                if (FindFace(edge.Curve.Evaluate(edge.Interval.Midpoint), tolerance) is not { } face || !supports.Add(face) ||
                    !current.TryImprintRetainedFilletRail(face, sheet, new(0), edgeId, out var cut, tolerance, token))
                    return null;
                current = cut.Target;
            }
            if (current._faces.Length != _faces.Length + 4 || supports.Count != 4 || !supports.Contains(a.Face) || !supports.Contains(b.Face))
                return null;
            // The two strips and two spandrels cut off by the four face insertions touch
            // the original guide endpoints. Their complements retain the original planar supports.
            var discarded = Enumerable.Range(0, current._faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => current.GetFaceEdgeIds(id).Any(edgeId =>
                {
                    var edge = current.GetEdge(edgeId);
                    return edge.StartVertex == from || edge.StartVertex == to || edge.EndVertex == from || edge.EndVertex == to;
                })).ToArray();
            if (featured)
            {
                if (current.AbsorbPiecewiseRoundoff(token) is not { } adjusted) return null;
                current = adjusted;
            }
            if (discarded.Length != 4 || !current.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return null;
            var retained = current.RemoveFaces(discarded, token);
            var merged = MergePiecewiseWithFaceSources(retained, sheet, cancellationToken: token);
            if (merged.ResultFaceSources.Length != _faces.Length + 1 || merged.ResultFaceSources.Count(source => source.FromSecond) != 1 ||
                merged.ResultFaceSources.Where(source => !source.FromSecond).Select(source => source.Face).Distinct().Count() != _faces.Length)
                return null;
            var band = new BrepFaceId(Array.FindIndex(merged.ResultFaceSources, source => source.FromSecond));
            var joined = featured ? merged.Result.AbsorbPiecewiseRoundoff(token) : merged.Result;
            var completed = joined?.RestoreRoundRegionMap(this, band, new(frame, radius), tolerance, token);
            if (completed is null) return null;
            var removedVolume = length * radius * radius * (1 - Math.PI / 4);
            var originalVolume = GetVolume(1e-8);
            var allowance = Math.Max(1e-7 * removedVolume, CertifiedGeometry.Gamma(512) * originalVolume);
            if (!(removedVolume > 16 * allowance &&
                Math.Abs(originalVolume - completed.GetVolume(1e-8) - removedVolume) <= allowance))
                return null;
            fillet = band;
            return completed;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }
    }

    private Brep? RestoreRoundRegionMap(Brep original, BrepFaceId band, CylinderFaceLabel cylinder, double tolerance,
        CancellationToken token)
    {
        if (_regions.Length != 2 || _shells.Length != 2 || _faces.Length != original._faces.Length + 1) return null;
        var face = GetFace(band);
        var surface = face.NurbsForm;
        if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius))) return null;
        var uv = (face.ModeledDomain ?? surface.ActiveSurfaceBounds).Midpoint;
        if (!surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, SplineKnotSide.Left, SplineKnotSide.Left)) return null;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var middle = surface.EvaluateDerivatives(uv.X, uv.Y, 0, 2, derivatives, SplineKnotSide.Left, SplineKnotSide.Left);
        var bend = normal.Dot(derivatives[1]);
        if (!(Math.Abs(bend) > 1e-12)) return null;
        // A face use points into its region. The curvature-side lies inside the fillet;
        // on this convex stock it inherits material, and its mate bounds the cut-away side.
        var reverseMaterial = bend < 0;
        var owners = _shells.Where(shell => shell.Faces.ToArray().Contains(new BrepFaceUse(band, reverseMaterial))).ToArray();
        var mates = _shells.Where(shell => shell.Faces.ToArray().Contains(new BrepFaceUse(band, !reverseMaterial))).ToArray();
        if (owners.Length != 1 || mates.Length != 1 || owners[0].Region == mates[0].Region ||
            GetRegion(owners[0].Region).IsExterior || !GetRegion(mates[0].Region).IsExterior)
            return null;
        var probe = middle.Along(normal, (reverseMaterial ? -1 : 1) * Math.Min(cylinder.Radius / 8, 16 * tolerance));
        if (original.ClassifyPoint(probe, tolerance: tolerance, bodyTolerance: tolerance).Region is not { } oldRegion ||
            original.GetRegion(oldRegion).IsVoid) return null;
        var regions = (BrepRegion[])_regions.Clone();
        var kept = GetRegion(owners[0].Region);
        regions[owners[0].Region.Index] = new(false, kept.Shells.ToArray(), isVoid: false);
        var faces = (BrepFace[])_faces.Clone();
        faces[band.Index] = face.WithSurfaceLabel(cylinder);
        var result = new Brep(_vertices, _edges, _loops, faces, _shells, regions, _authoredRadialUses, tolerance: Tolerance);
        return result.IsManifoldSolid && result.GetMaterialCensus() == (1, 0) &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            result.CheckOutwardSolid(cancellationToken: token).IsOutward ? result : null;
    }
}
