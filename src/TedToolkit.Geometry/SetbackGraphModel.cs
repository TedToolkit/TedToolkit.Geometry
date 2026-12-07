// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the G1 affine patches and plane equalities in SolidCore's blend/blend_setback/graph.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;
using static TedToolkit.Geometry.SetbackPolynomialBasis;

namespace TedToolkit.Geometry;

internal sealed record SetbackGraphModel(SetbackAffinePatch[] Patches, DenseMatrix PlaneEquations, double[] PlaneOffsets, double[] SingularAngles)
{
    // The two round-side rows and the two interior-side rows are Hermite
    // data for a cubic in the direction away from the retained round.
    private const int CrossDegree = 3;

    internal static SetbackGraphModel Create(SetbackGraphBoundary boundary, int degree)
    {
        if (degree is < 3 or > 9)
            throw new ArgumentOutOfRangeException(nameof(degree));
        var terms = ReadMonomials(degree);
        var count = boundary.Rounds.Length;
        var patches = new SetbackAffinePatch[2 * count];
        var angles = new double[patches.Length];
        Array.Fill(angles, -1);
        for (var i = 0; i < count; i++)
        {
            patches[i] = CreateBoundaryPatch(boundary, i, degree, terms);
            patches[count + i] = CreateInteriorPatch(boundary, i, degree, terms, out angles[count + i]);
        }

        var equations = new DenseMatrix(8 * count, terms.Length);
        var offsets = new double[equations.RowCount];
        var row = 0;
        for (var i = 0; i < count; i++)
        {
            var patch = patches[i];
            var v = patch.Base.DegreeV;
            for (var k = 2; k <= CrossDegree; k++)
            for (var column = 0; column <= 1; column++)
            for (var end = 0; end <= 1; end++)
            {
                var control = k * (v + 1) + (end == 0 ? column : v - column);
                var plane = boundary.Planes[(i + end) % count];
                var normalAxis = plane.Normal.Dot(boundary.Axis);
                foreach (var term in patch.Heights)
                    equations[row, term.Variable] += term.Coefficients.Controls[control] * normalAxis;
                offsets[row++] = -SetbackGraphBoundary.Offset(patch.Base.Controls[control], plane);
            }
        }
        return new(patches, equations, offsets, angles);
    }

    private static SetbackAffinePatch CreateBoundaryPatch(SetbackGraphBoundary boundary, int index, int degree,
        ReadOnlySpan<(int X, int Y)> terms)
    {
        var round = boundary.Rounds[index];
        var next = (index + 1) % boundary.Rounds.Length;
        var across = Math.Max(round.Position.Length, degree);
        var width = across + 1;
        var controls = new HomogeneousPoint3d[(CrossDegree + 1) * width];
        double[] speeds = [boundary.StartSpeed[index] / CrossDegree, boundary.EndSpeed[index] / CrossDegree];
        var start = boundary.BasePoints[index];
        var end = boundary.BasePoints[next];
        var startTangent = boundary.SpringTangents[index];
        var nextTangent = boundary.SpringTangents[next];
        var endTangent = new Vector2d(-nextTangent.X, -nextTangent.Y);

        // Each homogeneous component is elevated in the same parameter
        // after multiplying the retained round jet by the crossing speed.
        var components = new double[4][];
        for (var component = 0; component < components.Length; component++)
        {
            var column = component;
            var value = Elevate(Array.ConvertAll(round.Position, h => Component(h, column)), across);
            var jet = Elevate(Multiply(speeds, Array.ConvertAll(round.Derivative, h => Component(h, column))), across);
            var rows = new double[controls.Length];
            value.CopyTo(rows, 0);
            for (var i = 0; i < width; i++)
                rows[width + i] = value[i] + jet[i];
            if (component < 3)
            {
                var axisX = Component(boundary.AxisX, component);
                var axisY = Component(boundary.AxisY, component);
                var projection = Elevate([start.X * axisX + start.Y * axisY, end.X * axisX + end.Y * axisY], across);
                var cross = Elevate([startTangent.X * axisX + startTangent.Y * axisY,
                    endTangent.X * axisX + endTangent.Y * axisY], across);
                projection.CopyTo(rows, CrossDegree * width);
                for (var i = 0; i < width; i++)
                    rows[(CrossDegree - 1) * width + i] = projection[i] + cross[i] / CrossDegree;
            }
            else
                rows.AsSpan((CrossDegree - 1) * width).Fill(1);
            components[component] = rows;
        }
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(new(components[0][i], components[1][i], components[2][i]), components[3][i]);

        var a = boundary.Domain[index];
        var b = boundary.Domain[next];
        double[] x = [a.X, b.X], y = [a.Y, b.Y];
        double[] dx = [startTangent.X / boundary.Radius, endTangent.X / boundary.Radius];
        double[] dy = [startTangent.Y / boundary.Radius, endTangent.Y / boundary.Radius];
        var heights = new SetbackHeightBasis[terms.Length];
        for (var t = 0; t < terms.Length; t++)
        {
            var (px, py) = terms[t];
            var monomial = Elevate(AlongLine(px, py, x, y, degree), across);
            var directional = new double[degree + 1];
            if (px > 0)
                AddPartial(px, px - 1, py, dx);
            if (py > 0)
                AddPartial(py, px, py - 1, dy);
            var slope = Elevate(directional, across);
            var coefficients = new double[controls.Length];
            monomial.CopyTo(coefficients, CrossDegree * width);
            for (var i = 0; i < width; i++)
                coefficients[(CrossDegree - 1) * width + i] = monomial[i] + slope[i] / CrossDegree;
            heights[t] = new(t, new(CrossDegree, across, coefficients));

            void AddPartial(int factor, int xPower, int yPower, double[] direction)
            {
                var product = Elevate(Multiply(AlongLine(xPower, yPower, x, y, degree - 1), direction), degree);
                for (var i = 0; i < directional.Length; i++)
                    directional[i] += factor * product[i];
            }
        }
        return new(new(CrossDegree, across, controls), heights);
    }

    private static SetbackAffinePatch CreateInteriorPatch(SetbackGraphBoundary boundary, int index, int degree,
        ReadOnlySpan<(int X, int Y)> terms, out double angle)
    {
        angle = ReadInteriorAngle(boundary.Domain, index, boundary.SpringTangents[index]);
        return CreateInteriorPatch(boundary.Domain, index, degree, terms, boundary.Center, boundary.Radius,
            boundary.AxisX, boundary.AxisY);
    }

    internal static SetbackAffinePatch CreateInteriorPatch(ReadOnlySpan<Point2d> domain, int index, int degree,
        ReadOnlySpan<(int X, int Y)> terms, Point2d center, double radius, Vector3d axisX, Vector3d axisY)
    {
        var here = domain[index];
        var previous = domain[(index + domain.Length - 1) % domain.Length];
        var next = domain[(index + 1) % domain.Length];
        // In chart order these corners are the center, the two edge
        // midpoints, and the spring base shared by both boundary patches.
        var x = new BernsteinTensor(1, 1, [0, .5 * (here.X + previous.X), .5 * (here.X + next.X), here.X]);
        var y = new BernsteinTensor(1, 1, [0, .5 * (here.Y + previous.Y), .5 * (here.Y + next.Y), here.Y]);
        var elevatedX = x.CopyElevated(degree, degree);
        var elevatedY = y.CopyElevated(degree, degree);
        var points = new HomogeneousPoint3d[elevatedX.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(axisX.Scale(center.X + radius * elevatedX[i])
                .Add(axisY.Scale(center.Y + radius * elevatedY[i])), 1);

        var heights = new SetbackHeightBasis[terms.Length];
        for (var i = 0; i < terms.Length; i++)
        {
            var (a, b) = terms[i];
            heights[i] = new(i, OverPatch(a, b, x, y, degree));
        }
        return new(new(degree, degree, points), heights);
    }

    internal static double ReadInteriorAngle(ReadOnlySpan<Point2d> domain, int index, Vector2d sigma)
    {
        var here = domain[index];
        var previous = domain[(index + domain.Length - 1) % domain.Length];
        var next = domain[(index + 1) % domain.Length];
        var ds = new Vector2d((here.X - previous.X) * .5, (here.Y - previous.Y) * .5);
        var dt = new Vector2d((here.X - next.X) * .5, (here.Y - next.Y) * .5);
        var det = ds.X * dt.Y - ds.Y * dt.X;
        if (!(Math.Abs(det) > 0))
            throw new ArgumentException("The setback graph has a degenerate interior corner.");
        var angle = Math.Atan2((ds.X * sigma.Y - ds.Y * sigma.X) / det, (sigma.X * dt.Y - sigma.Y * dt.X) / det);
        if (angle < 0)
            angle += Math.PI;
        if (angle >= Math.PI)
            angle -= Math.PI;
        return angle;
    }

    private static double Component(HomogeneousPoint3d h, int component) =>
        component == 3 ? h.Weight : Component(h.Numerator, component);

    private static double Component(Vector3d v, int component) => component == 0 ? v.X : component == 1 ? v.Y : v.Z;
}
