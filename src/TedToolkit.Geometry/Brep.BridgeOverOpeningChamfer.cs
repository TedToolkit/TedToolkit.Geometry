// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued-wall section and cut-fit in SolidCore WR-696.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A selected chamfer would sever a proved bridge between two parts of the solid.</summary>
/// <param name="Edge">The original selected edge.</param>
/// <param name="RetrySetback">The smaller equal setback in model units that retains the bridge.</param>
public readonly record struct BrepChamferCutsThePartRefusal(BrepEdgeId Edge, double RetrySetback);

public sealed partial class Brep
{
    internal bool TryChamferBridgeOverOpening(BrepEdgeId edge, double setback, double proof, bool reportFit,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId chamferFace,
        out BrepChamferCutsThePartRefusal? refusal)
    {
        result = null;
        chamferFace = default;
        refusal = null;
        try
        {
            if (ReadBridgeRoundStock(edge, proof, token) is not { } stock)
                return false;

            var edgeZone = GetEdge(edge).Tolerance;
            var clearance = ((RoundedInterval)Math.Max(proof, Math.Max(Tolerance, edgeZone))).TightMultiply(2);
            if (!ReadBridgeChamferStations(stock, setback, clearance, out var front, out var back))
                return false;

            if (back.TightAdd(clearance).High < stock.Slot.Max.Z)
            {
                if (reportFit && ReadBridgeChamferFit(stock, setback, clearance, edgeZone > 0 ? edgeZone : Tolerance) is { } retry &&
                    ReadBridgeChamferStations(stock, retry, clearance, out var retryFront, out var retryBack) &&
                    retryBack.TightSubtract(clearance).Low > stock.Slot.Max.Z &&
                    BuildBridgeChamfer(stock, retry, retryFront, retryBack, proof, token, out _) is not null)
                    refusal = new(edge, retry);
                return false;
            }
            if (!(back.TightSubtract(clearance).Low > stock.Slot.Max.Z))
                return false;

            result = BuildBridgeChamfer(stock, setback, front, back, proof, token, out chamferFace);
            return result is not null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }

    private static bool ReadBridgeChamferStations(BridgeRoundStock stock, double setback, RoundedInterval clearance,
        out RoundedInterval front, out RoundedInterval back)
    {
        var outer = stock.Outer;
        var depth = ((RoundedInterval)outer.Max.Y).TightSubtract(outer.Min.Y);
        front = ((RoundedInterval)outer.Max.Z).TightSubtract(setback);
        back = front.TightAdd(depth);
        return ((RoundedInterval)setback).TightSubtract(clearance).Low > depth.High &&
            front.TightSubtract(clearance).Low > outer.Min.Z &&
            front.TightAdd(clearance).High < stock.Slot.Max.Z && back.IsFinite;
    }

    private static double? ReadBridgeChamferFit(BridgeRoundStock stock, double requested, RoundedInterval clearance, double zone)
    {
        // Use the native chord test for the bracket only. The actual retry has to
        // leave a positive bridge under the rounded interval proof above.
        return FindBridgeCutFit(stock, requested, clearance, zone, static (size, depth, roof) =>
            (size - depth) / size + (size - roof) / size <= 1 + 1e-12);
    }

    private Brep? BuildBridgeChamfer(BridgeRoundStock stock, double setback, RoundedInterval frontStation,
        RoundedInterval backStation, double proof, CancellationToken token, out BrepFaceId chamferFace)
    {
        chamferFace = default;
        var outer = stock.Outer;
        var near = new Point3d(outer.Min.X, outer.Min.Y, outer.Max.Z - setback);
        var far = new Point3d(outer.Min.X, outer.Max.Y, near.Z + (outer.Max.Y - outer.Min.Y));
        var stationBudget = proof / 16;
        if (frontStation.TightSubtract(near.Z).Magnitude > stationBudget ||
            backStation.TightSubtract(far.Z).Magnitude > stationBudget)
            return null;

        var back = new Point3d(outer.Min.X, outer.Max.Y, outer.Min.Z);
        var beveled = BrepPrimitives.CreateLinearSweep([Line(outer.Min, near), Line(near, far), Line(far, back), Line(back, outer.Min)],
            new(1, 0, 0), outer.Max.X - outer.Min.X);
        var toolSize = stock.Cutter.Max.OffsetFrom(stock.Cutter.Min);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(stock.Cutter.Min.OffsetFrom(default)),
            toolSize.X, toolSize.Y, toolSize.Z);
        var cut = Boolean(beveled, tool, BrepBooleanOperation.Difference, Tolerance, token);
        if (KeepBridgeRoundCarriers(cut, stock, proof, token) is not { } held ||
            !held.HasRetainedBridgeRoundBase(stock, out var planes) ||
            !held.TryReadBridgeChamferPlane(outer.Min.Y, frontStation, stationBudget, out var bevel) ||
            !planes.Add(bevel) || held.RestoreThinWallPlanes(planes) is not { } rebuilt ||
            !rebuilt.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !rebuilt.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;

        chamferFace = new(bevel);
        return rebuilt;

        static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    private bool TryReadBridgeChamferPlane(double frontY, RoundedInterval frontZ, double proof, out int bevel)
    {
        bevel = -1;
        var outward = ReadOutwardSides();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            if (plane is null || outward[i] is not { } reversed ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
                (reversed ? normal.Scale(-1) : normal).Dot(new(0, -1, 1)) <= 0 ||
                !FitsPlane(face.Surface, frontY, frontZ, proof))
                continue;
            if (bevel >= 0)
                return false;
            bevel = i;
        }

        return bevel >= 0;

        static bool FitsPlane(BSplineSurface form, double frontY, RoundedInterval frontZ, double proof)
        {
            foreach (var point in form.ControlPoints)
                if (((RoundedInterval)point.Z).TightSubtract(frontZ)
                    .TightSubtract(((RoundedInterval)point.Y).TightSubtract(frontY)).Magnitude > proof)
                    return false;
            return true;
        }
    }
}
