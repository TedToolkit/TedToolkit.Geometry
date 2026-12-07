// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the folded panel chart queries in solidcore/src/develop/fold.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A developed sheet placed in three dimensions with panel and bend evaluators.</summary>
public sealed class SheetFold
{
    private readonly ImmutableArray<RigidTransform2d> _flat;
    private readonly RigidTransform2d[] _inverse;
    private readonly SheetPanelChart[] _charts;
    private readonly double[] _middleAngles;

    internal SheetFold(ImmutableArray<Frame3d> panelFrames, ImmutableArray<FoldedSheetBend?> bends,
        ImmutableArray<SheetJointMismatch> loopMismatches, ImmutableArray<RigidTransform2d> flat,
        SheetPanelChart[] charts, double[] middleAngles)
    {
        PanelFrames = panelFrames;
        Bends = bends;
        LoopMismatches = loopMismatches;
        _flat = flat;
        _inverse = flat.Select(transform => transform.Inverse()).ToArray();
        _charts = charts;
        _middleAngles = middleAngles;
    }

    /// <summary>Gets the spatial frames of the authored panels, in panel order.</summary>
    public ImmutableArray<Frame3d> PanelFrames { get; }

    /// <summary>Gets the bend evaluators in joint order, with null entries for seams and rips.</summary>
    public ImmutableArray<FoldedSheetBend?> Bends { get; }

    /// <summary>Gets the position and angular residuals of additional joints after folding.</summary>
    public ImmutableArray<SheetJointMismatch> LoopMismatches { get; }

    /// <summary>Gets the rigid placement of a panel's neutral chart in the flat sheet.</summary>
    public RigidTransform2d GetFlatPlacement(int panel) => _flat[CheckPanel(panel)];

    /// <summary>Gets the authored chart of the given panel.</summary>
    public SheetPanelSurface GetPanelSurface(int panel) => _charts[CheckPanel(panel)].Surface;

    /// <summary>Maps an authored parameter to the flat sheet.</summary>
    /// <remarks>Angles of rolled panels are taken within half a turn of the authored outline's midpoint.</remarks>
    public Point2d GetFlatPoint(int panel, Point2d parameters)
    {
        var chart = _charts[CheckPanel(panel)];
        if (chart.Surface is not SheetPanelSurface.Plane)
            parameters = parameters with { Y = parameters.Y + Math.Tau *
                Math.Round((_middleAngles[panel] - parameters.Y) / Math.Tau, MidpointRounding.AwayFromZero) };
        return _flat[panel].Transform(chart.FlattenPoint(parameters));
    }

    /// <summary>Inverts a position of the flat sheet to the given panel's authored parameters.</summary>
    public Point2d GetPanelParameters(int panel, Point2d flatPoint) =>
        _charts[CheckPanel(panel)].GetParameters(_inverse[panel].Transform(flatPoint), _middleAngles[panel]);

    /// <summary>Evaluates the spatial point at an authored parameter and signed material depth.</summary>
    public Point3d EvaluatePanelSurface(int panel, Point2d parameters, double depth = 0) =>
        _charts[CheckPanel(panel)].Evaluate(parameters, depth, PanelFrames[panel]);

    /// <summary>Evaluates a flat point at the given depth on its folded panel.</summary>
    public Point3d EvaluatePanel(int panel, Point2d flatPoint, double depth = 0) =>
        EvaluatePanelSurface(panel, GetPanelParameters(panel, flatPoint), depth);

    /// <summary>Gets the axis around which the panel's angle turns positively, or null for a planar panel.</summary>
    public Line3d? GetPanelAxis(int panel)
    {
        var frame = PanelFrames[CheckPanel(panel)];
        return _charts[panel].Surface switch
        {
            SheetPanelSurface.Cylinder cylinder => new Line3d(frame.Origin, frame.ZAxis.Scale(cylinder.MaterialInward ? 1 : -1)),
            SheetPanelSurface.Cone cone => new Line3d(frame.Origin, frame.ZAxis.Scale(cone.MaterialInward ? 1 : -1)),
            _ => null,
        };
    }

    private int CheckPanel(int panel)
    {
        if ((uint)panel >= PanelFrames.Length)
            throw new ArgumentOutOfRangeException(nameof(panel));
        return panel;
    }
}
