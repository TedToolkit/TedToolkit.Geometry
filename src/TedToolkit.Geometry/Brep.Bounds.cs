// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the face and body axis-aligned enclosures in SmFace.cpp and SmBrep.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double BoundsModelTolerance = 1e-5;
    private const double MaximumFaceQueryCoordinate = 1e150;
    private static readonly Vector3d[] FaceBoundsDirections =
        [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];

    /// <summary>Gets an axis-aligned box of the face in model coordinates.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="mode">The support-enclosure or trimmed extremum calculation.</param>
    /// <param name="modelTolerance">The finite nonnegative model-space padding for loose bounds
    /// and the tolerance for trim membership during tight bounds evaluation.</param>
    /// <returns>The requested face bounds.</returns>
    /// <remarks>The loose path uses edges and vertices when the support has a linear parameter direction.
    /// Otherwise it uses the full support control net. Tight bounds include the boundary and directional
    /// support maxima that belong to the trimmed face. A face with only point loops uses a conservative
    /// enclosure of its modeled support.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, mode, or model tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The face or its bounds exceed the available precision.</exception>
    public Bounds3d GetFaceBounds(BrepFaceId face, BrepBoundsMode mode = BrepBoundsMode.Loose,
        double modelTolerance = BoundsModelTolerance)
    {
        var entity = RequireFaceForQuery(face);
        ValidateBoundsOptions(mode, modelTolerance);
        return GetFaceBounds(entity, mode == BrepBoundsMode.Tight, modelTolerance);
    }

    /// <summary>Gets an axis-aligned box of this body, including standalone edges and vertices.</summary>
    /// <param name="mode">The support-enclosure or trimmed extremum calculation.</param>
    /// <param name="modelTolerance">The finite nonnegative model-space padding for each loose
    /// entity box and the tolerance for trim membership during tight bounds evaluation.</param>
    /// <returns>The union of the requested entity bounds, or an empty box for an empty body.</returns>
    /// <remarks>A loose face enclosure already contains its face-level padding before it contributes
    /// to the body union. The tight path refines an edge or face whose support box extends the current union.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The mode or model tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A body entity or a bound exceeds the available precision.</exception>
    public Bounds3d GetBounds(BrepBoundsMode mode = BrepBoundsMode.Loose, double modelTolerance = BoundsModelTolerance)
    {
        ValidateBoundsOptions(mode, modelTolerance);
        var tight = mode == BrepBoundsMode.Tight;
        var bounds = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        if (!tight)
            bounds = PadBounds(bounds, modelTolerance);

        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var loose = GetEdgeBounds(id);
            if (!tight)
                bounds = bounds.Union(PadBounds(loose, modelTolerance));
            else if (!EnclosesBounds(bounds, loose))
                bounds = bounds.Union(GetEdgeBounds(id, BrepBoundsMode.Tight));
        }
        foreach (var face in _faces)
        {
            var loose = GetFaceBounds(face, tight: false, modelTolerance);
            if (!tight)
                bounds = bounds.Union(PadBounds(loose, modelTolerance));
            else if (!EnclosesBounds(bounds, loose))
                bounds = bounds.Union(GetFaceBounds(face, tight: true, modelTolerance));
        }
        return bounds;
    }

    private Bounds3d GetFaceBounds(BrepFace face, bool tight, double modelTolerance)
    {
        var surface = face.Surface;
        if (!tight && (surface.DegreeU != 1 && surface.DegreeV != 1 || face.Loops.IsEmpty))
            return surface.GetControlNetBounds(modelTolerance);

        var supportBounds = tight ? surface.GetControlNetBounds() : Bounds3d.Empty;
        if (tight)
            CheckFaceBoundsCoordinates(supportBounds);
        if (face.Loops.IsEmpty)
            return surface.GetTightBounds();

        var boundary = GetFaceBoundary(face);
        var bounds = Bounds3d.Empty;
        foreach (var vertex in boundary.Vertices)
            bounds = bounds.Include(GetVertex(vertex).Point);
        if (tight)
            CheckFaceBoundsCoordinates(bounds);
        if (boundary.Edges.Length == 0)
            return tight ? bounds.Union(supportBounds) : PadBounds(bounds.Union(surface.GetControlNetBounds()), modelTolerance);

        var mode = tight ? BrepBoundsMode.Tight : BrepBoundsMode.Loose;
        foreach (var edge in boundary.Edges)
        {
            if (tight)
                CheckFaceBoundsCoordinates(GetEdgeBounds(edge));
            bounds = bounds.Union(GetEdgeBounds(edge, mode));
        }
        if (!tight)
            return PadBounds(bounds, modelTolerance);
        if (surface.IsPlanar() || EnclosesBounds(bounds, PadBounds(supportBounds, modelTolerance)))
            return bounds;

        // A proved rectangular trim permits an enclosure search without enumerating stationary points.
        // This also handles a fitted sweep with a nearly constant support along an entire section.
        if (face.Loops.Length == 1 && GetLoop(face.Loops[0]).TrimCount == 4 &&
            CertifiedFaceTrims.TryCreate(this, face) is { } trims &&
            trims.OuterBounds.TryIntersect(surface.ActiveSurfaceBounds, out var rectangle) && trims.CoversRectangle(rectangle))
            return bounds.Union(surface.GetTightBounds(rectangle, tolerance: 1e-6));

        var region = new FaceUvRegion(this, face);
        foreach (var direction in FaceBoundsDirections)
        {
            var extrema = surface.FindDirectionalMaxima(direction, new(CoordinateTolerance: 1e-6), region.Domain);
            foreach (var extremum in extrema)
                if (region.Contains(extremum.Parameters.Min, modelTolerance, extremum.Point))
                    bounds = bounds.Include(extremum.Point);
        }
        return bounds;
    }

    private static void CheckFaceBoundsCoordinates(Bounds3d bounds)
    {
        // SolidCore's tight face query checks the enclosures before doing directional solves.
        if (!bounds.IsInitial && (Beyond(bounds.Min.X) || Beyond(bounds.Min.Y) || Beyond(bounds.Min.Z) ||
                Beyond(bounds.Max.X) || Beyond(bounds.Max.Y) || Beyond(bounds.Max.Z)))
            throw new ArithmeticException("A face geometry coordinate exceeds 1e150 model units.");

        static bool Beyond(double coordinate) => Math.Abs(coordinate) is > MaximumFaceQueryCoordinate and < double.MaxValue;
    }

    private static void ValidateBoundsOptions(BrepBoundsMode mode, double modelTolerance)
    {
        if (mode is not (BrepBoundsMode.Loose or BrepBoundsMode.Tight))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (!(modelTolerance >= 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
    }

    private static Bounds3d PadBounds(Bounds3d bounds, double padding)
    {
        if (bounds.IsInitial)
            return bounds;
        var result = bounds.Expand(padding);
        if (!result.Min.IsFinite || !result.Max.IsFinite)
            throw new ArithmeticException("The padded bounds exceed the finite coordinate range.");
        return result;
    }

    private static bool EnclosesBounds(Bounds3d outer, Bounds3d inner) =>
        inner.IsInitial || !outer.IsInitial && outer.Contains(inner.Min) && outer.Contains(inner.Max);
}
