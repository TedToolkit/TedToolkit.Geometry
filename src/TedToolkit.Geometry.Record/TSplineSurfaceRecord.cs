// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/tspline_surface.rs::{Definition,Run} to the world-space surface record.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A continuous chain of grid edges on one indexed T-spline line.</summary>
/// <param name="IsColumn">True for a fixed U line, false for a fixed V line.</param>
/// <param name="Line">The fixed line index.</param>
/// <param name="From">First vertex station along the run.</param>
/// <param name="To">Last vertex station, included.</param>
public readonly record struct TSplineRunRecord(bool IsColumn, int Line, int From, int To);

/// <summary>A portable rational T-spline including the frame, short lines and junctions.</summary>
/// <param name="DegreeU">The odd degree in U.</param>
/// <param name="DegreeV">The odd degree in V.</param>
/// <param name="KnotsU">Column coordinates in parameter space, including the frame.</param>
/// <param name="KnotsV">Row coordinates in parameter space, including the frame.</param>
/// <param name="Runs">Index-space runs. A line can have more than one run.</param>
/// <param name="Controls">Cartesian positions in increasing row order, U varying fastest within each row.</param>
/// <param name="Weights">One positive weight per control, including unit weights.</param>
public sealed record TSplineSurfaceRecord(int DegreeU, int DegreeV, ImmutableArray<double> KnotsU, ImmutableArray<double> KnotsV,
    ImmutableArray<TSplineRunRecord> Runs, ImmutableArray<Coordinate3> Controls, ImmutableArray<double> Weights) : SurfaceRecord
{
    /// <summary>Checks the stored dimensions, numeric data and index ranges before constructing a T-mesh.</summary>
    /// <remarks>The kernel also checks intersections, the outer frame and the local basis at each anchor.</remarks>
    /// <exception cref="ArgumentException">A field is missing, unbounded, unordered or inconsistent.</exception>
    public void ValidateStructure()
    {
        CheckLines(KnotsU, DegreeU);
        CheckLines(KnotsV, DegreeV);
        BrepRecord.Require((long)KnotsU.Length * KnotsV.Length <= 1 << 20, "The index mesh exceeds the grid budget.");
        BrepRecord.Require(!Runs.IsDefaultOrEmpty && Runs.Length <= 1 << 20, "Supply the edge runs within the mesh budget.");
        foreach (var run in Runs)
        {
            var count = run.IsColumn ? KnotsU.Length : KnotsV.Length;
            var extent = run.IsColumn ? KnotsV.Length : KnotsU.Length;
            BrepRecord.Require((uint)run.Line < (uint)count && run.From >= 0 && run.From < run.To && run.To < extent,
                "A run must connect two stations on a grid line.");
        }
        BrepRecord.Require(!Controls.IsDefaultOrEmpty && Controls.Length <= KnotsU.Length * KnotsV.Length &&
            !Weights.IsDefaultOrEmpty, "The grid requires a weighted control net.");
        BrepRecord.ValidateControls(Controls, Weights);

        static void CheckLines(ImmutableArray<double> knots, int degree)
        {
            BrepRecord.Require(degree is >= 1 and <= 15 && degree % 2 == 1, "A T-spline needs a supported odd degree.");
            BrepRecord.Require(!knots.IsDefault && knots.Length > degree && knots.Length <= 4096, "Invalid line count.");
            var last = double.NegativeInfinity;
            foreach (var knot in knots)
            {
                BrepRecord.Require(double.IsFinite(knot) && knot >= last, "The grid lines must be finite and nondecreasing.");
                last = knot;
            }
        }
    }
}
