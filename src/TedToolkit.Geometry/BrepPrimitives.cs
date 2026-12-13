// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts planar primitives in SmPrimitiveCreation and the plane support of SmSurface::CreatePlaneWith3DCurves, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Constructs exact boundary representations of geometric primitives.</summary>
public static partial class BrepPrimitives
{
    private static readonly Bounds2d UnitParameters = new(0, 0, 1, 1);

    /// <summary>Creates a rectangular planar sheet with two oriented face uses.</summary>
    /// <param name="frame">The minimum-U, minimum-V corner and orthonormal in-plane axes.</param>
    /// <param name="width">The positive length along the frame's X axis.</param>
    /// <param name="height">The positive length along the frame's Y axis.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is nonfinite or nonpositive.</exception>
    /// <exception cref="ArithmeticException">The planar extent cannot be represented in double precision.</exception>
    public static Brep CreatePlanarRectangle(Frame3d frame, double width, double height)
    {
        ValidateFrame(frame);
        RequirePositive(width, nameof(width));
        RequirePositive(height, nameof(height));
        return CreateRectangleSheet(new(CreatePlanarSupport(frame, new(0, 0, width, height)), [new(0)]));
    }

    /// <summary>Creates a rectangular sheet in the original coordinates of an affine plane.</summary>
    /// <param name="plane">The plane supplying the point at (0, 0) and the displacement per unit of U and V.</param>
    /// <param name="domain">The finite rectangle in the plane's coordinates. Its axes can be skew in model space.</param>
    /// <returns>A sheet with two oriented face uses sharing the same affine support.</returns>
    /// <exception cref="ArgumentNullException">The plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle has a nonpositive or nonfinite extent.</exception>
    /// <exception cref="ArithmeticException">The rectangle collapses or a corner exceeds double precision.</exception>
    public static Brep CreatePlanarRectangle(PlanarSurface3d plane, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(plane);
        return CreateRectangleSheet(new(plane, domain, [new(0)]));
    }

    internal static Brep CreateRectangularSplineSheet(BSplineSurface surface, IBrepFaceLabel? label) =>
        CreateRectangleSheet(new(surface, [new(0)], false, surfaceLabel: label), useIsocurves: true);

    private static Brep CreateRectangleSheet(BrepFace face, bool useIsocurves = false)
    {
        var surface = face.Surface;
        var (min, max) = (surface.ActiveSurfaceBounds.Min, surface.ActiveSurfaceBounds.Max);
        Point3d[] uv = [new(min.X, min.Y, 0), new(max.X, min.Y, 0), new(max.X, max.Y, 0), new(min.X, max.Y, 0)];
        var vertices = Array.ConvertAll(uv, corner => new BrepVertex(surface.Evaluate(corner.X, corner.Y)));
        var edges = new BrepEdge[vertices.Length];
        var uses = new BrepEdgeUse[vertices.Length];
        for (var i = 0; i < vertices.Length; i++)
        {
            var next = (i + 1) % vertices.Length;
            var trim = new LineSegment3d(uv[i], uv[next]);
            if (useIsocurves)
            {
                var edge = i switch
                {
                    0 => surface.CreateIsoCurveAtV(min.Y),
                    1 => surface.CreateIsoCurveAtU(max.X),
                    2 => surface.CreateIsoCurveAtV(max.Y).Reverse(),
                    _ => surface.CreateIsoCurveAtU(min.X).Reverse(),
                };
                var interval = new ParameterInterval(edge.DomainStart, edge.DomainEnd);
                edges[i] = new(edge, interval, new(i), new(next));
                uses[i] = new(new(i), false, trim.ToBSplineCurve().Reparameterize(interval));
            }
            else
            {
                var segment = new LineSegment3d(vertices[i].Point, vertices[next].Point);
                edges[i] = new(segment, new(0, 1), new BrepVertexId(i), new BrepVertexId(next));
                uses[i] = new(new(i), false, trim);
            }
        }
        return CreateSheet(face, vertices, edges, uses);
    }

    /// <summary>Creates a planar disk with one closed circular edge and two oriented face uses.</summary>
    /// <param name="frame">The center and orthonormal in-plane axes. The seam vertex lies along the positive X axis.</param>
    /// <param name="radius">The positive radius of the boundary circle.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius is nonfinite or nonpositive.</exception>
    /// <exception cref="ArithmeticException">The support or circular boundary exceeds double precision.</exception>
    public static Brep CreatePlanarCircle(Frame3d frame, double radius)
    {
        ValidateFrame(frame);
        RequirePositive(radius, nameof(radius));
        // The native support uses the circle's quadratic control hull. Its
        // four middle controls lie at the corners of the circumscribed square.
        var x = frame.XAxis;
        var y = frame.YAxis;
        var extentX = Math.Abs(x.X) + Math.Abs(y.X);
        var extentY = Math.Abs(x.Y) + Math.Abs(y.Y);
        var extentZ = Math.Abs(x.Z) + Math.Abs(y.Z);
        var halfSide = (1.1 * double.Hypot(double.Hypot(extentX, extentY), extentZ)) * radius;
        if (!(halfSide > 0 && double.IsFinite(2 * halfSide)))
            throw new ArithmeticException("The planar circle support exceeds the finite coordinate range.");
        var supportFrame = Frame3d.FromPlane(frame.ZAxis, 0).Translate(frame.Origin.OffsetFrom(default));
        var surface = CreatePlanarSupport(supportFrame, new(-halfSide, -halfSide, halfSide, halfSide));
        var uDirection = supportFrame.ToLocal(frame.XAxis);
        var vDirection = supportFrame.ToLocal(frame.YAxis);
        if (!Frame3d.TryCreate(new(.5, .5, 0), new(uDirection.X, uDirection.Y, 0), new(vDirection.X, vDirection.Y, 0),
                out var trimFrame))
            throw new ArithmeticException("The circular trim frame cannot be represented.");

        var circle = new Circle3d(frame, radius);
        // create_circle builds this face from its spatial curve. Native face queries
        // subsequently create the coedge pcurve the managed primitive constructs here.
        var parameterCircle = Brep.MarkNativeSynthesizedUvTrim(new Circle3d(trimFrame, .5 * (radius / halfSide)));
        var vertex = new BrepVertexId(0);
        var edge = new BrepEdge(circle, new(0, Math.Tau), vertex, vertex);
        return CreateSheet(new(surface, [new(0)]), [new(circle.Evaluate(0))], [edge], [new(new(0), false, parameterCircle)]);
    }

    private static BSplineSurface CreatePlanarSupport(Frame3d frame, Bounds2d parameters)
        => CreatePlane(frame, parameters).Reparameterize(UnitParameters);

    private static BSplineSurface CreatePlane(Frame3d frame, Bounds2d parameters)
    {
        var surface = BSplineSurface.CreatePlanePatch(frame, parameters);
        var corners = surface.ControlPoints;
        if (!corners[2].OffsetFrom(corners[0]).TryNormalizeDirection(out var u) ||
            !corners[1].OffsetFrom(corners[0]).TryNormalizeDirection(out var v) || !u.Cross(v).TryUnitize(out _))
            throw new ArithmeticException("The planar primitive collapses at the available coordinate precision.");
        return surface;
    }

    private static Brep CreateSheet(BrepFace face, BrepVertex[] vertices, BrepEdge[] edges, BrepEdgeUse[] uses) =>
        new(vertices, edges, [new(uses)], [face],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);

    private static void RequirePositive(double length, string name)
    {
        if (!(length > 0 && double.IsFinite(length)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static void ValidateFrame(Frame3d frame)
    {
        const double roundoff = 1e-12;
        if (!frame.Origin.IsFinite ||
            !(Math.Abs(frame.XAxis.LengthSquared - 1) <= roundoff && Math.Abs(frame.YAxis.LengthSquared - 1) <= roundoff &&
              Math.Abs(frame.XAxis.Dot(frame.YAxis)) <= roundoff))
            throw new ArgumentException("A planar primitive requires a finite orthonormal frame.", nameof(frame));
    }
}
