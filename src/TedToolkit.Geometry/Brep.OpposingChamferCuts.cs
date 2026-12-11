// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Builds the separate straight pocket chamfers in solidcore-ops/tests/blend_crossing.rs (#21417).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryBuildOpposingPocketChamfers(BrepEdgeId first, BrepEdgeId second, double width, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] bevels)
    {
        result = null;
        bevels = [];
        if (_faces.Any(face => face.MassAttribute is not null || ReadJoinPlane(face) is null) ||
            _edges.Any(edge => edge.MassAttribute is not null || !IsAffineBooleanEdge(edge.Curve)) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null) ||
            !TryReadOpposingChamferContact(first, second, width, token, out var land) || !land.HasSeparation)
            return false;
        var precision = _vertices.Max(v => v.Point.MaximumMagnitude) * CertifiedGeometry.Gamma(256) + 1e-12;
        if (!(width > 100 * Math.Max(precision, Tolerance)) ||
            !MakeCutter(land.First, out var a, out var firstCorners, out var firstRemoved) ||
            !MakeCutter(land.Second, out var b, out var secondCorners, out var secondRemoved)) return false;

        var body = this;
        var before = body.GetVolume(1e-10);
        var zone = Math.Max(Tolerance, Math.Max(_vertices.Max(v => v.Tolerance), _edges.Max(e => e.Tolerance)));
        foreach (var (cutter, removal) in new[] { (a, firstRemoved), (b, secondRemoved) })
        {
            token.ThrowIfCancellationRequested();
            var cut = Boolean(body, cutter, BrepBooleanOperation.Difference, cancellationToken: token).UpdateTolerances(token).Body;
            if (cut.Faces.Length != body.Faces.Length + 1 || !cut.IsManifoldSolid || cut.GetMaterialCensus() != (1, 0) ||
                cut._edges.Any(e => e.Tolerance > zone + precision) || cut._vertices.Any(v => v.Tolerance > zone + precision) ||
                !cut.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid) return false;
            var after = cut.GetVolume(1e-10);
            if (!(after > 0 && before > after && Math.Abs((before - after) - removal) <=
                Math.Max(CertifiedGeometry.Gamma(4096) * before, 1e-9 * removal))) return false;
            body = cut;
            before = after;
        }
        if (!FindBevel(body, firstCorners, out var firstFace) || !FindBevel(body, secondCorners, out var secondFace) ||
            firstFace == secondFace) return false;
        result = body;
        bevels = [firstFace, secondFace];
        return true;

        bool MakeCutter(LandRail rail, [NotNullWhen(true)] out Brep? cutter, out Point3d[] corners, out double removal)
        {
            cutter = null;
            corners = [];
            removal = 0;
            var down = rail.Down;
            var travel = rail.Last.OffsetFrom(rail.First);
            if (Math.Abs(down.Dot(rail.Start.WallNormal)) > 1e-12 || Math.Abs(down.Dot(rail.End.WallNormal)) > 1e-12 ||
                Math.Abs(down.Dot(rail.Inward)) > 1e-12 || Math.Abs(down.Dot(travel)) > precision) return false;
            var startAlignment = rail.Start.TowardFar.Dot(rail.Inward);
            var endAlignment = rail.End.TowardFar.Dot(rail.Inward);
            // The end faces continue into their respective pocket, away from the land.
            if (!(startAlignment < -1e-12 && endAlignment < -1e-12)) return false;
            var startOffset = rail.Start.TowardFar.Scale(width / startAlignment);
            var endOffset = rail.End.TowardFar.Scale(width / endAlignment);
            if (startOffset.Subtract(endOffset).Length > precision ||
                !(rail.Start.Length > startOffset.Length && rail.End.Length > endOffset.Length)) return false;
            corners = [rail.First.Along(startOffset, 1), rail.Last.Along(endOffset, 1),
                rail.Last.Along(down, width), rail.First.Along(down, width)];
            // Continue the right triangle into the existing void and above the top so only its bevel
            // and the two end planes coincide with the intended cut boundaries.
            Point3d[] p = [rail.First.Along(startOffset, -.5).Along(down, -.5 * width),
                rail.First.Along(startOffset, 1.5).Along(down, -.5 * width),
                rail.First.Along(startOffset, -.5).Along(down, 1.5 * width)];
            var profile = new BSplineCurve[3];
            for (var i = 0; i < 3; i++)
                profile[i] = new(1, [p[i], p[(i + 1) % 3]], [0, 0, 1, 1]);
            removal = width * width * .5 * travel.Length;
            cutter = BrepPrimitives.CreateLinearSweep(profile, travel, travel.Length);
            return true;
        }

        bool FindBevel(Brep candidate, Point3d[] corners, out BrepFaceId faceId)
        {
            faceId = default;
            var count = 0;
            for (var i = 0; i < candidate._faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var face = candidate._faces[i];
                if (face.Loops.Length != 1 || candidate.GetLoop(face.Loops[0]).TrimCount != 4) continue;
                var vertices = candidate.GetFaceBoundary(face).Vertices;
                if (vertices.Length != 4 || !corners.All(p => vertices.Count(v =>
                        candidate.GetVertex(v).Point.OffsetFrom(p).Length <= precision) == 1)) continue;
                faceId = new(i);
                count++;
            }
            return count == 1;
        }
    }
}
