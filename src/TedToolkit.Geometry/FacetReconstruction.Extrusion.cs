// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's straight extrusion and profile nesting in mesh_reconstruction. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    internal static Brep? TryExtrusion(FacetShellData mesh, FacetReconstructionAxis[] axes, double tolerance,
        CancellationToken cancellationToken)
    {
        var size = FacetReconstructionInput.Size(mesh.Points);
        var epsilon = FacetReconstructionInput.WeldingTolerance(size, tolerance);
        var sourceVolume = FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000).SignedVolume;
        if (!(sourceVolume > 0 && double.IsFinite(sourceVolume)))
            return null;
        foreach (var axis in axes.Take(16))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (MatchSection(mesh, axis.Direction, epsilon, cancellationToken) is not { } section)
                continue;
            var raw = section.Rings.Select(SectionPolygon).ToArray();
            var fitted = section.Rings.Select(ring => FitSectionRing(ring, tolerance, epsilon)).ToArray();
            if (BuildCertifiedExtrusion(sourceVolume, section.Frame, section.Height, size, epsilon, tolerance, raw, fitted,
                    cancellationToken) is { } candidate)
                return candidate;
        }
        return null;
    }

    private static Brep? BuildCertifiedExtrusion(double sourceVolume, Frame3d frame, double height, double size, double epsilon,
        double tolerance, PlanarProfileLoop[] raw, PlanarProfileLoop[] fitted, CancellationToken cancellationToken)
    {
        if (!(sourceVolume > 0 && double.IsFinite(sourceVolume)))
            return null;
        try
        {
            if (NestSection(raw, fitted, epsilon, size, cancellationToken) is not { } profiles)
                return null;
            var body = CreateSectionPrism(profiles, frame, height, cancellationToken);
            if (!body.IsManifoldSolid)
                return null;
            var perimeter = fitted.SelectMany(loop => loop.Segments).Sum(segment => segment is ProfileArc arc
                ? arc.Radius * Math.Abs(arc.SweepRadians)
                : segment.End.OffsetFrom(segment.Start).Length);
            var rebuilt = body.GetVolume(1e-7);
            return double.IsFinite(rebuilt) && rebuilt > 0 &&
                Math.Abs(rebuilt - sourceVolume) <= perimeter * height * tolerance + epsilon * size * size ? body : null;
        }
        catch (Exception error) when (error is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }

    private static Brep CreateSectionPrism(PlanarProfileRegion[] profiles, Frame3d frame, double height,
        CancellationToken cancellationToken)
    {
        var prism = profiles.Length == 1
            ? BrepPrimitives.CreateProfilePrism(profiles[0], frame, 0, height)
            : BrepPrimitives.CreateCompoundProfilePrism(profiles, frame, 0, height, cancellationToken);
        return prism.PromotePlanarSkinWalls(prism.Faces.Length, 5e-7, out _, cancellationToken).WithCertifiedSweepSupports();
    }

    private static PlanarProfileRegion[]? NestSection(PlanarProfileLoop[] raw, PlanarProfileLoop[] fitted, double epsilon,
        double size, CancellationToken cancellationToken)
    {
        var nesting = new bool[raw.Length, raw.Length];
        var owners = new int[raw.Length];
        var work = 0L;
        for (var i = 0; i < raw.Length; i++)
        for (var j = i + 1; j < raw.Length; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            work += (long)raw[i].Segments.Length * raw[j].Segments.Length;
            if (work > 16_000_000 ||
                raw[i].Contains(raw[j].Segments[0].Start) is not { } ab ||
                raw[j].Contains(raw[i].Segments[0].Start) is not { } ba ||
                ab && ba ||
                !CheckIntersection(raw[i], raw[j], ab, ba) ||
                !CheckIntersection(fitted[i], fitted[j], ab, ba))
                return null;
            nesting[i, j] = ab;
            nesting[j, i] = ba;
            if (ab)
                owners[j]++;
            if (ba)
                owners[i]++;
        }
        var holes = new List<PlanarProfileLoop>[raw.Length];
        var outer = Enumerable.Range(0, raw.Length).Where(index => owners[index] % 2 == 0).ToArray();
        var areas = fitted.Select(loop => Math.Abs(loop.GetSignedArea().Value)).ToArray();
        foreach (var i in outer)
            holes[i] = [];
        for (var i = 0; i < raw.Length; i++)
        {
            if (owners[i] % 2 == 0)
                continue;
            var owner = -1;
            foreach (var region in outer)
                if (nesting[region, i] && (owner < 0 || areas[region] < areas[owner]))
                    owner = region;
            if (owner < 0)
                return null;
            holes[owner].Add(Counterclockwise(fitted[i]).Reverse());
        }
        return [.. outer.Select(i => new PlanarProfileRegion(Counterclockwise(fitted[i]), [.. holes[i]]))];

        bool CheckIntersection(PlanarProfileLoop a, PlanarProfileLoop b, bool ab, bool ba)
        {
            var overlap = PlanarProfileBoolean.Combine([new(Counterclockwise(a), [])], [new(Counterclockwise(b), [])],
                PlanarBooleanOperation.Intersection, Math.Clamp(epsilon, 1e-9, 1), cancellationToken);
            var expected = ab ? Math.Abs(b.GetSignedArea().Value) : ba ? Math.Abs(a.GetSignedArea().Value) : 0;
            var area = overlap.Sum(region => Math.Abs(region.Outer.GetSignedArea().Value) -
                region.Holes.Sum(loop => Math.Abs(loop.GetSignedArea().Value)));
            return Math.Abs(area - expected) <= epsilon * Math.Max(size, 1) * 10;
        }

        static PlanarProfileLoop Counterclockwise(PlanarProfileLoop loop) =>
            loop.GetSignedArea().Value >= 0 ? loop : loop.Reverse();
    }
}
