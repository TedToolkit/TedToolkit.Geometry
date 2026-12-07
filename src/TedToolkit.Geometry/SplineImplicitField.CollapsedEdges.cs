// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts collapsed chart edges in ssi/src/trace2d.rs::divide_poles and emit_found.

namespace TedToolkit.Geometry;

public sealed partial class SplineImplicitField
{
    private (SplineImplicitField Field, Point2d[] Poles) DivideCollapsedEdges(BSplineSurface surface)
    {
        var height = surface.ControlPointCountV;
        var width = surface.ControlPointCountU;
        var polynomial = Polynomial;
        var clear = _coefficientScale * 1e-11;
        var poles = new List<Point2d>(2);
        Divide(SurfaceParameterAxis.U, SurfaceBoundarySides.MinimumU, 0, 1, height, new(Domain.Min.X, Domain.V.Midpoint));
        Divide(SurfaceParameterAxis.U, SurfaceBoundarySides.MaximumU, (width - 1) * height, 1, height, new(Domain.Max.X, Domain.V.Midpoint));
        Divide(SurfaceParameterAxis.V, SurfaceBoundarySides.MinimumV, 0, height, width, new(Domain.U.Midpoint, Domain.Min.Y));
        Divide(SurfaceParameterAxis.V, SurfaceBoundarySides.MaximumV, height - 1, height, width, new(Domain.U.Midpoint, Domain.Max.Y));
        return poles.Count == 0
            ? (this, [])
            : (new(polynomial, Domain, _hasScale, _continuesAfterU, _continuesAfterV, _coefficientScale), poles.ToArray());

        void Divide(SurfaceParameterAxis axis, SurfaceBoundarySides side, int start, int stride, int count, Point2d midpoint)
        {
            if (!SurfaceIntersections.IsCollapsedIntersectionRow(surface.ControlPoints, start, stride, count))
                return;
            var divided = false;
            while ((axis == SurfaceParameterAxis.U ? polynomial.DegreeU : polynomial.DegreeV) > 0 &&
                polynomial.TryDivideBoundaryFactor(side, clear, out var rest))
            {
                polynomial = rest;
                divided = true;
            }
            if (divided)
                poles.Add(midpoint);
        }
    }

    private sealed partial class FieldTrace
    {
        private void ClassifyPole(Point2d parameters)
        {
            var pole = Evaluate(parameters);
            var near = 1e-9 * surface.GetControlNetBounds().Size.Length;
            if (_sections.Any(section =>
                Evaluate(section.Evaluate(section.SweepInterval.Min)).OffsetFrom(pole).Length <= near ||
                Evaluate(section.Evaluate(section.SweepInterval.Max)).OffsetFrom(pole).Length <= near) ||
                _junctions.Any(junction => junction.BranchExits.ToArray().Any(exit => Evaluate(exit).OffsetFrom(pole).Length <= near)))
            {
                AddJunction(parameters, []);
                return;
            }
            if (equation.TryProject(pole, out var foot) &&
                foot.OffsetFrom(pole).Length <= tolerance && !_contacts.Any(existing => Evaluate(existing).OffsetFrom(pole).Length <= near))
                _contacts.Add(parameters);
        }
    }
}
