// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pair_tools and pair_intersects in SolidCore's solidcore-ops/src/finger_joint.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The dimensions and assignment of an alternating finger joint.</summary>
/// <param name="FingerCount">The number of interior fingers from 1 to 64.</param>
/// <param name="Clearance">The nonnegative total cutter clearance in the feature frame.</param>
/// <param name="EdgeOffset">The nonnegative end allowance in the feature frame.</param>
/// <param name="Invert">Whether the second plate retains the intervals normally assigned to the first.</param>
public sealed record FingerJointSpecification(int FingerCount, double Clearance = 0, double EdgeOffset = 0, bool Invert = false);

/// <summary>The compound cutters to subtract from two finger-jointed plates.</summary>
/// <param name="First">The cutters in the first plate's original coordinates, or null when it needs none.</param>
/// <param name="Second">The cutters in the second plate's original coordinates, or null when it needs none.</param>
public sealed record FingerJointCutterPair(BrepRecord? First, BrepRecord? Second);

public static partial class BrepOperations
{
    /// <summary>Constructs alternating cutters for every connected overlap between two placed plates.</summary>
    /// <param name="first">The first original plate record.</param>
    /// <param name="second">The second original plate record.</param>
    /// <param name="specification">The finger count, dimensions and material assignment.</param>
    /// <param name="firstToWorld">The affine placement of the first plate.</param>
    /// <param name="secondToWorld">The affine placement of the second plate.</param>
    /// <param name="featureToWorld">The affine placement in which the joint dimensions are measured.</param>
    /// <param name="cancellationToken">Cancels the intersection and cutter construction.</param>
    /// <returns>The two compounds in their respective plate coordinates. Parallel axes and zero-volume overlaps return null.</returns>
    /// <exception cref="ArgumentException">A placement is singular or nonaffine.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The count or dimensions are invalid.</exception>
    /// <exception cref="NotSupportedException">A plate axis or the required Boolean geometry cannot be resolved.</exception>
    public static FingerJointCutterPair? CreateFingerJointCutters(BrepRecord first, BrepRecord second,
        FingerJointSpecification specification, Transform3d firstToWorld = default, Transform3d secondToWorld = default,
        Transform3d featureToWorld = default, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(specification);
        if (specification.FingerCount is < 1 or > 64 ||
            !(specification.Clearance >= 0 && double.IsFinite(specification.Clearance) &&
              specification.EdgeOffset >= 0 && double.IsFinite(specification.EdgeOffset)))
            throw new ArgumentOutOfRangeException(nameof(specification));
        cancellationToken.ThrowIfCancellationRequested();
        var (a, b) = PlaceFingerJointPlates(first, second, firstToWorld, secondToWorld, featureToWorld);
        var firstNormal = a.GetFingerJointPlateAxis(cancellationToken) ??
            throw new NotSupportedException("The first plate has no unique thickness axis.");
        var secondNormal = b.GetFingerJointPlateAxis(cancellationToken) ??
            throw new NotSupportedException("The second plate has no unique thickness axis.");
        if (FingerJointGeometry.GetJointDirection(firstNormal, secondNormal) is not { } line)
            return null;
        var overlap = Brep.Boolean(a, b, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
        if (overlap.GetMaterialCensus().SolidCount == 0)
            return null;

        var square = Math.Abs(firstNormal.Dot(secondNormal)) <= 1e-6;
        var firstTools = new List<BrepRecord>();
        var secondTools = new List<BrepRecord>();
        var record = BrepConverter.ToRecord(overlap);
        var intoFirst = featureToWorld.Then(InvertFingerJointPlacement(firstToWorld, nameof(firstToWorld)));
        var intoSecond = featureToWorld.Then(InvertFingerJointPlacement(secondToWorld, nameof(secondToWorld)));

        foreach (var index in record.GetMaterialRegionIndices())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = BrepConverter.ToKernel(record.ExtractMaterialRegions([index]).Record);
            var bounds = region.GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
            var min = bounds.Min;
            var size = bounds.Size;
            var origin = new Point3d(min.X + size.X * .5, min.Y + size.Y * .5, min.Z + size.Z * .5);
            AddTools(region, a, firstNormal, retainFirst: !specification.Invert, intoFirst, firstTools, origin);
            AddTools(region, b, secondNormal, retainFirst: specification.Invert, intoSecond, secondTools, origin);
        }
        return new(Compound(firstTools), Compound(secondTools));

        void AddTools(Brep region, Brep plate, Vector3d normal, bool retainFirst, Transform3d intoPlate,
            List<BrepRecord> tools, Point3d origin)
        {
            if (!FingerJointGeometry.TryCreateFrame(origin, line, normal, out var frame))
                throw new NotSupportedException("The overlap has no finite, independent joint frame.");
            var fromJoint = Transform3d.FromFrame(frame);
            var toJoint = Transform3d.FromFrame(frame.Inverse());
            var output = fromJoint.Then(intoPlate);
            var local = region.Transform(toJoint);
            var overlapBounds = local.GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
            var plateBounds = plate.Transform(toJoint).GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
            var intervals = FingerJointGeometry.CreatePattern(overlapBounds.X, specification.FingerCount,
                specification.EdgeOffset, specification.Clearance);
            var clip = square && specification.Clearance == 0 &&
                Brep.Boolean(Box(overlapBounds), local, BrepBooleanOperation.Difference, cancellationToken: cancellationToken)
                    .GetMaterialCensus().SolidCount > 0;
            foreach (var interval in intervals)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (interval.RetainedByFirstPlate == retainFirst)
                    continue;
                var tool = clip
                    ? ClipFingerJointOverlap(local, overlapBounds, interval.Span, cancellationToken)
                    : Box(FingerJointGeometry.GetCutterBounds(interval, plateBounds, overlapBounds, specification.Clearance));
                if (tool.GetMaterialCensus().SolidCount > 0)
                    tools.Add(BrepConverter.ToRecord(tool.Transform(output)));
            }
        }

        static BrepRecord? Compound(List<BrepRecord> tools) => tools.Count switch
        {
            0 => null,
            1 => tools[0],
            _ => BrepRecord.CreateMaterialCompound(tools).Record,
        };
    }

    /// <summary>Checks for material overlap between two plates in the shared feature frame.</summary>
    /// <param name="first">The first plate record.</param>
    /// <param name="second">The second plate record.</param>
    /// <param name="firstToWorld">The affine placement of the first plate.</param>
    /// <param name="secondToWorld">The affine placement of the second plate.</param>
    /// <param name="featureToWorld">The affine placement of the comparison frame.</param>
    /// <param name="cancellationToken">Cancels the intersection.</param>
    /// <returns>True when the two plates share a positive-volume material region.</returns>
    public static bool FingerJointPlatesIntersect(BrepRecord first, BrepRecord second, Transform3d firstToWorld = default,
        Transform3d secondToWorld = default, Transform3d featureToWorld = default, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (a, b) = PlaceFingerJointPlates(first, second, firstToWorld, secondToWorld, featureToWorld);
        return Brep.Boolean(a, b, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken)
            .GetMaterialCensus().SolidCount > 0;
    }

    private static (Brep First, Brep Second) PlaceFingerJointPlates(BrepRecord first, BrepRecord second,
        Transform3d firstToWorld, Transform3d secondToWorld, Transform3d featureToWorld)
    {
        var inverse = InvertFingerJointPlacement(featureToWorld, nameof(featureToWorld));
        return (BrepConverter.ToKernel(first).Transform(firstToWorld.Then(inverse)),
            BrepConverter.ToKernel(second).Transform(secondToWorld.Then(inverse)));
    }

    private static Transform3d InvertFingerJointPlacement(Transform3d placement, string parameterName) =>
        placement.TryInvertAffine(out var inverse) ? inverse :
            throw new ArgumentException("The joint placement must be a finite invertible affine map.", parameterName);

    private static Brep ClipFingerJointOverlap(Brep overlap, Bounds3d bounds, ParameterInterval span,
        CancellationToken cancellationToken)
    {
        // For zero clearance the cutter already covers the overlap across its thickness and depth.
        // Two transverse sections suffice to keep its material inside the assigned finger interval.
        var domain = bounds.YZ.Expand(Math.Max(overlap.Tolerance, 1e-5));
        var part = span.Min > bounds.Min.X ? CutAt(overlap, span.Min).Positive : overlap;
        return span.Max < bounds.Max.X ? CutAt(part, span.Max).Negative : part;

        (Brep Negative, Brep Positive) CutAt(Brep body, double x)
        {
            var plane = new PlanarSurface3d(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1));
            return body.SplitBody(plane, domain, cancellationToken) ??
                throw new NotSupportedException("The stepped overlap could not be sectioned into closed cutter bodies.");
        }
    }

    private static Brep Box(Bounds3d bounds)
    {
        var size = bounds.Size;
        var min = bounds.Min;
        return BrepPrimitives.CreateBox(default, size.X, size.Y, size.Z).Translate(new(min.X, min.Y, min.Z));
    }
}
