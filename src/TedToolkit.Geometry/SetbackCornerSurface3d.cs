// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SetbackFill and SetbackDefinition in SolidCore's surface/procedural_blend/corner.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed class SetbackFillDefinition3d
{
    private readonly Lazy<SetbackFill> _fill;

    internal SetbackFillDefinition3d(ImmutableArray<SetbackFace> faces, ImmutableArray<SetbackRound> rounds,
        int order, double tolerance, bool convex, double containment, SetbackFill? built = null)
    {
        if (order is not (1 or 2) || !(tolerance > 0 && double.IsFinite(tolerance) && double.IsFinite(containment)) ||
            faces.IsDefault || rounds.IsDefault || faces.Length != rounds.Length || faces.Length < 3)
            throw new ArgumentException("A setback requires a finite tolerance and one round per support, with at least three supports.");
        Faces = faces;
        Rounds = rounds;
        Order = order;
        Tolerance = tolerance;
        Convex = convex;
        Containment = containment;
        _fill = new(() => built ?? Build());
    }

    internal ImmutableArray<SetbackFace> Faces { get; }
    internal ImmutableArray<SetbackRound> Rounds { get; }
    internal int Order { get; }
    internal double Tolerance { get; }
    internal bool Convex { get; }
    internal double Containment { get; }

    internal BSplineSurface ReadPatch(int index)
    {
        if (index < 0 || index / 2 >= Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(index), "The patch is outside the setback fill.");
        return _fill.Value.Patches[index];
    }

    internal Brep CreatePatchSheet() => SetbackPatchTopology.CreateSheet(_fill.Value, this, Tolerance);

    internal bool TryClosePreparedShell(Brep retained, [NotNullWhen(true)] out Brep? solid,
        IReadOnlyList<BrepVertexId>? survivingSourceVertices = null, double sourceTolerance = 0)
    {
        solid = null;
        var boundary = 0;
        for (var i = 0; i < retained.Edges.Length; i++)
        {
            if (retained.GetRadialEdgeUses(new(i)).Length == 1)
                boundary++;
        }
        if (boundary != 3 * Faces.Length)
            return false;
        var sheet = CreatePatchSheet();
        BrepVertexId[] vertexMap = [];
        var sewn = survivingSourceVertices is null
            ? BrepStitcher.ClosePreparedOpening(retained, sheet, Tolerance)
            : BrepStitcher.ClosePreparedOpeningWithVertexMap(retained, sheet, Tolerance, out vertexMap);
        if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != boundary ||
            sewn.Body.Faces.Length != retained.Faces.Length + sheet.Faces.Length || sewn.Body.GetMaterialCensus() != (1, 0))
            return false;

        var joined = 0;
        for (var i = 0; i < sewn.Body.Edges.Length; i++)
        {
            var uses = sewn.Body.GetRadialEdgeUses(new(i));
            if (uses.Length != 2)
                return false;
            if ((uses[0].Face.Index < retained.Faces.Length) != (uses[1].Face.Index < retained.Faces.Length))
                joined++;
        }
        if (joined != boundary)
            return false;
        solid = survivingSourceVertices is not null && vertexMap.Length == retained.Vertices.Length + sheet.Vertices.Length
            ? sewn.Body.WithCoveredCurvedSetbackJunctions(retained, survivingSourceVertices, vertexMap, Math.Min(sourceTolerance, Tolerance))
            : sewn.Body;
        return true;
    }

    internal static SetbackFillDefinition3d FromBuilt(SetbackPreparation source, SetbackGraphBoundary boundary,
        SetbackFill fill, double tolerance)
    {
        var containment = RequireContainment(SetbackPlanarContainment.ReadBound(fill.Patches, boundary.WorldPlanes,
            boundary.Convex, tolerance), tolerance);
        return FromBuilt(source, fill, order: 1, tolerance, boundary.Convex, containment);
    }

    internal static SetbackFillDefinition3d FromBuilt(SetbackPreparation source, SetbackHahnBoundary boundary,
        SetbackFill fill, double tolerance)
    {
        var containment = RequireContainment(SetbackPlanarContainment.ReadKeptBound(fill.Patches, boundary.Planes, tolerance), tolerance);
        var first = boundary.Planes[0];
        var convex = fill.Patches[0].Evaluate(0, .5).OffsetFrom(first.Point).Dot(first.Normal) < 0;
        return FromBuilt(source, fill, order: 2, tolerance, convex, containment);
    }

    private static SetbackFillDefinition3d FromBuilt(SetbackPreparation source, SetbackFill fill,
        int order, double tolerance, bool convex, double containment) =>
        new([.. source.Faces], [.. source.Rounds], order, tolerance, convex, containment, fill);

    private SetbackFill Build()
    {
        var faces = Faces.AsSpan();
        var roundSpan = Rounds.AsSpan();
        if (Faces.Any(face => face.Surface is not PlanarSurface3d))
        {
            if (Order != 1)
                throw new ArgumentException("A setback with curved supports requires a G1 fill.");
            var curved = SetbackCurvedBoundary.Create(faces, roundSpan, Tolerance);
            var solved = SetbackCurvedGraph.Create(curved, Tolerance) ??
                throw new ArgumentException("The recorded curved setback graph cannot be rebuilt.");
            var cycleFaces = Array.ConvertAll(curved.Cycle, side => side.FaceIndex);
            RequireContainment(SetbackCurvedContainment.ReadBound(solved.Patches, faces, cycleFaces, curved.Convex), Tolerance);
            return solved;
        }
        if (Order == 2)
        {
            var hahn = SetbackHahnBoundary.Create(faces, roundSpan, faceOrder: 2, Tolerance);
            var smooth = SetbackHahnFill.Create(hahn, Tolerance) ??
                throw new ArgumentException("The recorded G2 setback cannot be rebuilt.");
            RequireContainment(SetbackPlanarContainment.ReadKeptBound(smooth.Patches, hahn.Planes, Tolerance), Tolerance);
            return smooth;
        }
        var cycle = SetbackCorner.ReadCycle(faces, roundSpan, Order, Tolerance);
        var boundary = SetbackGraphBoundary.Create(faces, roundSpan, cycle, Tolerance);
        var fill = SetbackPlanarGraph.Create(boundary, Tolerance) ??
            throw new ArgumentException("The recorded setback graph cannot be rebuilt.");
        RequireContainment(SetbackPlanarContainment.ReadBound(fill.Patches, boundary.WorldPlanes, boundary.Convex, Tolerance), Tolerance);
        return fill;
    }

    private static double RequireContainment(double bound, double tolerance)
    {
        if (!(bound <= tolerance && double.IsFinite(bound)))
            throw new ArgumentException("The setback fill extends beyond a support.");
        return bound;
    }
}

internal sealed record SetbackCornerFaceLabel(SetbackFillDefinition3d Fill, int PatchIndex) : IBrepFaceLabel
{
    internal void CertifyForm(BSplineSurface form)
    {
        if (!form.CertifyCornerNet(Fill.ReadPatch(PatchIndex), Fill.Tolerance))
            throw new ArgumentException("The setback surface does not match this patch of its fill.", nameof(form));
    }
}

internal sealed class SetbackCornerSurface3d : ISurface3d
{
    private SetbackCornerSurface3d(SetbackCornerFaceLabel definition, BSplineSurface surface)
    {
        Definition = definition;
        Surface = surface;
    }

    internal SetbackCornerFaceLabel Definition { get; }
    internal BSplineSurface Surface { get; }

    internal static SetbackCornerSurface3d Rebuild(SetbackCornerFaceLabel definition, BSplineSurface? form = null)
    {
        if (form is null)
            form = definition.Fill.ReadPatch(definition.PatchIndex);
        else
            definition.CertifyForm(form);
        return new(definition, form);
    }

    public Point3d Evaluate(double u, double v) => Surface.Evaluate(u, v);

    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Surface.EvaluateWithDerivatives(u, v);
}
