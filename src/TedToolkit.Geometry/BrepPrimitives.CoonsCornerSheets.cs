// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single-surface corner face in SolidCore's blend/fillet_corner/p1.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds the face of a prepared Coons corner from its original spatial boundaries.</summary>
    /// <param name="uAtMinimumV">The lower boundary and its support, increasing in U.</param>
    /// <param name="uAtMaximumV">The upper boundary and its support, increasing in U.</param>
    /// <param name="vAtMinimumU">The left boundary and its support, increasing in V.</param>
    /// <param name="vAtMaximumU">The right boundary and its support, increasing in V.</param>
    /// <param name="modelTolerance">The positive tolerance for constructing the patch and joining its boundaries.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels construction and boundary certification.</param>
    /// <returns>A two-sided sheet whose ordinary edges retain the original curves and their parameter intervals.</returns>
    /// <remarks>An exact collapsed boundary is represented by a singular trim on the patch.</remarks>
    /// <inheritdoc cref="BSplineSurface.CreateCoonsCornerPatch" path="/exception"/>
    public static Brep CreateCoonsCornerSheet(CoonsCornerSide uAtMinimumV, CoonsCornerSide uAtMaximumV,
        CoonsCornerSide vAtMinimumU, CoonsCornerSide vAtMaximumU, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        var surface = BSplineSurface.CreateCoonsCornerPatch(uAtMinimumV, uAtMaximumV, vAtMinimumU, vAtMaximumU,
            modelTolerance, tangencyToleranceRadians, cancellationToken);
        // UV counterclockwise order. Each pair remains in the source curve's positive direction.
        BSplineCurve[] curves = [uAtMinimumV.Boundary, vAtMaximumU.Boundary, uAtMaximumV.Boundary, vAtMinimumU.Boundary];
        Point3d[] uv = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        bool[] collapsed = new bool[4];
        var roots = new[] { 0, 1, 2, 3 };
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = curves[i];
            var section = i switch
            {
                0 => surface.CreateIsoCurveAtV(0),
                1 => surface.CreateIsoCurveAtU(1),
                2 => surface.CreateIsoCurveAtV(1),
                _ => surface.CreateIsoCurveAtU(0),
            };
            if (!curve.FitsAlignedCurve(section, modelTolerance))
                throw new ArithmeticException("The corner patch boundary does not follow the original edge within tolerance.");
            var controls = curve.ControlPoints;
            if (controls.ContainsAnyExcept(controls[0]))
                continue;
            collapsed[i] = true;
            var start = Root(i);
            var end = Root((i + 1) % 4);
            roots[Math.Max(start, end)] = Math.Min(start, end);
        }

        var boundary = new SolidBoundary(modelTolerance);
        var vertices = new BrepVertexId?[4];
        var trims = new BrepTrim[4];
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = (i + 1) % 4;
            var reversed = i >= 2;
            var (first, last) = reversed ? (next, i) : (i, next);
            var (start, end) = (Vertex(first), Vertex(last));
            var source = curves[i];
            var range = new ParameterInterval(source.DomainStart, source.DomainEnd);
            var parameterCurve = new LineSegment3d(uv[first], uv[last]).ToBSplineCurve().Reparameterize(range);
            if (collapsed[i])
                trims[i] = new(null, start, reversed, parameterCurve);
            else
                trims[i] = new(boundary.AddSplineEdge(source, start, end), null, reversed, parameterCurve);
        }
        boundary.AddTrimmedFace(surface, trims);
        return boundary.Build(closed: false);

        BrepVertexId Vertex(int index)
        {
            var root = Root(index);
            var point = uv[root];
            return vertices[root] ??= boundary.AddVertex(surface.Evaluate(point.X, point.Y), allowCoincident: true);
        }

        int Root(int index)
        {
            while (roots[index] != index)
                index = roots[index];
            return index;
        }
    }
}
