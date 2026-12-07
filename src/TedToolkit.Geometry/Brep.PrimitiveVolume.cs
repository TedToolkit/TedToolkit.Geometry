// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the primitive flux certificate in topology/brep/primitive_outward.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Certifies positive oriented volume by comparing a closed body with an ideal primitive.</summary>
    /// <param name="template">The primitive kind, placement and dimensions against which to check the body.</param>
    /// <param name="enclosure">An outward interval on the original body and its gap allowance on success.</param>
    /// <param name="cancellationToken">Cancels the topology, surface and trim scans.</param>
    /// <returns>True when the matched charts, trims and closing traces prove a strictly positive volume.</returns>
    /// <remarks>The body can deviate from the ideal model if the certified flux error leaves a positive lower bound.
    /// The certificate uses the full constructor charts. Invalid template dimensions and unsupported charts return false.</remarks>
    /// <exception cref="ArgumentNullException">The template is null.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryCertifyOutwardPrimitive(BrepPrimitiveTemplate template, out BrepVolumeEnclosure enclosure,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(template);
        enclosure = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (CheckTopology(cancellationToken).Length != 0 || !IsManifoldSolid)
            return false;
        return TryEnclosePrimitiveVolume(template, out enclosure, cancellationToken);
    }

    private bool TryEnclosePrimitiveVolume(BrepPrimitiveTemplate template, out BrepVolumeEnclosure enclosure,
        CancellationToken cancellationToken)
    {
        enclosure = default;
        try
        {
            return TryEnclosePrimitiveCore(template, out enclosure, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryEnclosePrimitiveCore(BrepPrimitiveTemplate template, out BrepVolumeEnclosure enclosure,
        CancellationToken cancellationToken)
    {
        enclosure = default;
        var model = ReadPrimitiveModel(template);
        var frame = template.Frame;
        if (model is null || !model.Volume.IsFinite || model.Faces.Length != _faces.Length ||
            !frame.Origin.IsFinite || frame.CheckAxes() != FrameAxisIssues.None)
            return false;
        var axisX = new RoundedVector3d(frame.XAxis);
        var axisY = new RoundedVector3d(frame.YAxis);
        var axisZ = new RoundedVector3d(frame.ZAxis);
        var determinant = axisX.Dot(axisY.Cross(axisZ));
        if (!(determinant.Low > 0 && determinant.IsFinite) || !HasPrimitiveMaterialSides())
            return false;

        var sides = new List<PrimitiveTrace>?[_edges.Length];
        var used = new bool[model.Faces.Length];
        Interval faceError = default, height = default, open = default;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Loops is not [var loop] || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return false;
            var bestIndex = -1;
            PrimitiveFaceCheck? best = null;
            for (var i = 0; i < model.Faces.Length; i++)
                if (!used[i] && ReadPrimitiveFace(face, GetLoop(loop), model.Faces[i], frame) is { } candidate &&
                    (best is null || candidate.Error.High < best.Error.High))
                    (bestIndex, best) = (i, candidate);
            if (best is null)
                return false;
            used[bestIndex] = true;
            faceError = faceError.TightAdd(best.Error);
            height = Math.Max(height.High, best.Height.High);
            open = open.TightAdd(best.OpenLength);
            foreach (var side in best.Traces)
                (sides[side.Edge.Index] ??= []).Add(side);
        }

        Interval stripArea = default;
        foreach (var side in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (side is not [var a, var b] || a.Forward == b.Forward ||
                !TryBoundPrimitiveNet(a.Ideal, b.Ideal, 0, 0, out var pair))
                return false;
            var width = a.Error.TightAdd(b.Error).TightAdd(pair.PositionError);
            stripArea = stripArea.TightAdd(width.TightMultiply(a.Speed.TightMultiply(2).TightAdd(b.Speed)));
            open = open.TightAdd(width.TightMultiply(2));
        }

        // The closing corner curves have length at most open and span an area at most open²/4.
        var caps = open.TightMultiply(open).TightDivide(4);
        var closure = height.TightAdd(open).TightMultiply(stripArea.TightAdd(caps));
        var allowance = faceError.TightAdd(closure);
        var bound = model.Volume.TightAdd(new(-allowance.High, allowance.High)).TightDivide(determinant);
        var worldClosure = closure.TightDivide(determinant);
        if (!(bound.Low > 0 && bound.IsFinite && worldClosure.IsFinite))
            return false;
        enclosure = new(bound.Low, bound.High, worldClosure.High);
        return true;
    }

    private BrepPrimitiveTemplate? IdentifyCurvedPrimitive()
    {
        if (_faces is [var face])
            return face.SurfaceLabel switch
            {
                SphereFaceLabel sphere => new BrepPrimitiveTemplate.Sphere(sphere.Frame, sphere.Radius),
                TorusFaceLabel torus => new BrepPrimitiveTemplate.Torus(torus.Frame, torus.MajorRadius, torus.MinorRadius),
                _ => null,
            };
        if (_faces.Length == 3)
            foreach (var wall in _faces)
                if (wall.SurfaceLabel is CylinderFaceLabel cylinder)
                {
                    var surface = wall.Surface;
                    var upper = surface.ControlPoints[surface.ControlPointCountV - 1];
                    var height = upper.GetSignedProjection(cylinder.Frame.Origin, cylinder.Frame.ZAxis);
                    return new BrepPrimitiveTemplate.Cylinder(cylinder.Frame, cylinder.Radius, height);
                }
        return null;
    }

    private bool HasPrimitiveMaterialSides()
    {
        var counts = new (int Outward, int Inward)[_faces.Length];
        foreach (var shell in _shells)
        {
            var isVoid = _regions[shell.Region.Index].IsVoid;
            foreach (var use in shell.Faces)
            {
                // The models use outward UV charts. The material side has the opposite sense.
                if (use.IsReversed == isVoid)
                    return false;
                if (isVoid)
                    counts[use.Face.Index].Outward++;
                else
                    counts[use.Face.Index].Inward++;
            }
        }
        return counts.All(count => count == (1, 1));
    }

    private sealed record PrimitiveFaceCheck(Interval Error, Interval Height, Interval OpenLength, List<PrimitiveTrace> Traces);

    private sealed record PrimitiveTrace(BrepEdgeId Edge, bool Forward, RoundedSplineControl[] Ideal, Interval Error, Interval Speed);

    private PrimitiveFaceCheck? ReadPrimitiveFace(BrepFace face, BrepLoop loop, PrimitiveFace template, Frame3d frame)
    {
        var surface = face.Surface;
        if (surface.DegreeU != template.DegreeU || surface.DegreeV != template.DegreeV ||
            surface.ControlPointCountU != template.CountU || surface.ControlPointCountV != template.CountV ||
            !TryReadPrimitiveChart(surface.KnotsU, template.DegreeU, template.CountU, out var u) ||
            !TryReadPrimitiveChart(surface.KnotsV, template.DegreeV, template.CountV, out var v))
            return null;

        var net = ReadPrimitiveNet(face, frame);
        if (!TryBoundPrimitiveNet(net, template.Net, u.Slope, v.Slope, out var bounds))
            return null;
        var trim = template.Trim == PrimitiveTrim.Rectangle
            ? ReadPrimitiveRectangle(loop, surface.ActiveSurfaceBounds, template, net, u, v)
            : ReadPrimitiveDisc(loop, surface.ActiveSurfaceBounds, template);
        if (trim is null)
            return null;

        var margin = trim.Error;
        if (template.DegreeU == 1 && template.DegreeV == 1)
        {
            // A bilinear plane's basis is valid beyond its modeled rectangle, for example at a rounded disk rim.
            if (net.Any(control => control.Weight != (Interval)1))
                return null;
            var extension = ((Interval)1).TightAdd(margin.TightMultiply(2));
            bounds = bounds.Scale(extension.TightMultiply(extension));
        }

        var height = Upper(bounds.Position.TightAdd(bounds.PositionError));
        var flux = height.TightMultiply(BoundingAreaDerivative(bounds.U, bounds.V, bounds.TemplateU, bounds.TemplateV));
        var fluxError = bounds.PositionError.TightMultiply(bounds.TemplateU.TightMultiply(bounds.TemplateV))
            .TightAdd(height.TightMultiply(bounds.UError.TightMultiply(bounds.V).TightAdd(bounds.TemplateU.TightMultiply(bounds.VError))));
        var perimeter = template.Trim == PrimitiveTrim.Rectangle ? (Interval)4 : PrimitivePi;
        var tube = margin.TightMultiply(2).TightMultiply(perimeter).TightAdd(PrimitivePi.TightMultiply(margin).TightMultiply(margin));
        var lip = bounds.U.TightAdd(bounds.V);
        var traces = new List<PrimitiveTrace>(trim.Edges.Count);
        foreach (var side in trim.Edges)
            traces.Add(new(side.Edge, side.Forward, side.Ideal,
                bounds.PositionError.TightAdd(lip.TightMultiply(side.UvError)).TightAdd(side.ParameterError),
                lip.TightMultiply(side.Speed)));
        return new(Upper(fluxError.TightAdd(tube.TightMultiply(flux))), height,
            trim.OpenLength.TightMultiply(lip).TightAdd(trim.PoleLength), traces);

        static Interval BoundingAreaDerivative(Interval u, Interval v, Interval tu, Interval tv) =>
            Math.Max(u.TightMultiply(v).High, tu.TightMultiply(tv).High);
    }

    private static RoundedSplineControl[] ReadPrimitiveNet(BrepFace face, Frame3d frame)
    {
        var surface = face.Surface;
        var controls = surface.ControlPoints;
        var weights = surface.Weights;
        var result = new RoundedSplineControl[controls.Length];
        var origin = new RoundedVector3d(frame.Origin);
        if (face.Plane is { } plane)
        {
            var domain = surface.ActiveSurfaceBounds;
            var a = Difference(new(plane.Origin), origin);
            var du = new RoundedVector3d(plane.AxisU);
            var dv = new RoundedVector3d(plane.AxisV);
            result[0] = Homogeneous(Local(a + du * domain.Min.X + dv * domain.Min.Y), 1);
            result[1] = Homogeneous(Local(a + du * domain.Min.X + dv * domain.Max.Y), 1);
            result[2] = Homogeneous(Local(a + du * domain.Max.X + dv * domain.Min.Y), 1);
            result[3] = Homogeneous(Local(a + du * domain.Max.X + dv * domain.Max.Y), 1);
        }
        else
            for (var i = 0; i < controls.Length; i++)
                result[i] = Homogeneous(Local(Difference(new(controls[i]), origin)), weights.IsEmpty ? 1 : weights[i]);
        return result;

        RoundedVector3d Local(RoundedVector3d point) =>
            new(point.Dot(new(frame.XAxis)), point.Dot(new(frame.YAxis)), point.Dot(new(frame.ZAxis)));
    }
}
