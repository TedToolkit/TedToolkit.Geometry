// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP assembly placement decoder in solidcore-record/src/step/product.rs and
// operator_axes in solidcore-step/src/read.rs.

using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    /// <summary>Reads a STEP assembly axis placement or Cartesian operator in this reader's representation units.</summary>
    /// <param name="id">An axis placement or three-dimensional Cartesian operator instance.</param>
    /// <returns>The affine placement in millimeters, with the authored Cartesian directions and signed scales.</returns>
    /// <remarks>A two-dimensional placement lies in the XY plane. When the second axis is omitted, the first and
    /// third directions or their defaults supply an orthonormal frame before scaling.</remarks>
    /// <exception cref="StepGeometryException">The entity, its coordinates, or its directions and scales do not define a placement.</exception>
    public Transform3d ReadAssemblyPlacement(ulong id)
    {
        var entity = RequireEntity(id);
        if (entity.Name is "AXIS2_PLACEMENT_2D" or "AXIS2_PLACEMENT_3D")
        {
            var dimension = entity.Name == "AXIS2_PLACEMENT_2D" ? 2 : 3;
            var origin = ReadPoint(ReferenceAt(entity, 1, "placement location"), dimension);
            var axis = dimension == 2 ? null : ReadRatios(2, 3, true);
            var reference = ReadRatios(dimension == 2 ? 2 : 3, dimension, true);
            if (Transform3d.TryCreateStepPlacement(origin, out var frame, axis, reference))
                return frame;
        }
        else if (entity.Name is "CARTESIAN_TRANSFORMATION_OPERATOR_3D" or "CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM")
        {
            var hasSeparateScales = entity.Name == "CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM";
            var firstAttribute = ReadOperatorLabelCount(entity, hasSeparateScales);
            var origin = ReadPoint(ReferenceAt(entity, firstAttribute + 2, "operator origin"));
            var x = ReadRatios(firstAttribute, 3, false);
            var y = ReadRatios(firstAttribute + 1, 3, false);
            var z = ReadRatios(firstAttribute + 4, 3, false);
            if (y is null && (x is not null || z is not null))
            {
                const double directionFloor = 1e-12;
                var axis = z ?? new Vector3d(0, 0, 1);
                if (!axis.TryGetLengthAndDirection(out var axisLength, out var unitZ) || !(axisLength > directionFloor))
                    throw new StepGeometryException(id, "The transformation axes are parallel or degenerate.");
                var reference = x ?? (Math.Abs(unitZ.X) == 1 && unitZ.Y == 0 && unitZ.Z == 0
                    ? new Vector3d(0, 1, 0) : new Vector3d(1, 0, 0));
                if (!reference.TryGetLengthAndDirection(out var referenceLength, out var unitReference) || !(referenceLength > directionFloor))
                    throw new StepGeometryException(id, "The transformation axes are parallel or degenerate.");
                // Cross the normalized ratios before reconstructing X to avoid subtracting
                // nearly equal projections and normalizing a roundoff residual as a direction.
                var cross = unitZ.Cross(unitReference);
                if (!(cross.Length > directionFloor) ||
                    !cross.TryNormalizeDirection(out var crossY))
                    throw new StepGeometryException(id, "The transformation axes are parallel or degenerate.");
                x = crossY.Cross(unitZ);
                z = unitZ;
                // In the one-dimensional complement of X and Z, projecting +Y only
                // chooses the sign of Z × X. A vanishing projection keeps the cross product.
                y = crossY.Y < -directionFloor ? crossY.Scale(-1) : crossY;
            }
            if (Transform3d.TryCreateStepOperator(origin, out var frame, x, y, z, ReadScale(firstAttribute + 3),
                    hasSeparateScales ? ReadScale(firstAttribute + 5) : null,
                    hasSeparateScales ? ReadScale(firstAttribute + 6) : null))
                return frame;
        }
        throw new StepGeometryException(id, "The instance does not define an assembly placement.");

        Vector3d? ReadRatios(int index, int dimension, bool optionalReference)
        {
            var value = entity.Parameters.ElementAtOrDefault(index);
            if (value is StepParameter.Reference reference)
                return ReadComponents(RequireEntity(reference.Id, "DIRECTION"), dimension);
            if (optionalReference || value is null or StepParameter.Omitted or StepParameter.Derived)
                return null;
            throw new StepGeometryException(id, "Expected a reference to a direction.");
        }

        double? ReadScale(int index)
        {
            var value = entity.Parameters.ElementAtOrDefault(index);
            return value is null or StepParameter.Omitted or StepParameter.Derived ? null : ReadFiniteNumber(id, value);
        }
    }

    private static int ReadOperatorLabelCount(StepEntity entity, bool hasSeparateScales)
    {
        var parameters = entity.Parameters;
        var withDescription = hasSeparateScales ? 9 : 7;
        // When axis1 is unset, the parameter count distinguishes it from an unset description.
        return parameters.ElementAtOrDefault(1) switch
        {
            StepParameter.Reference => 1,
            StepParameter.Omitted or StepParameter.Derived when parameters.Length + 1 == withDescription => 1,
            _ when parameters.Length == withDescription + 1 && parameters[2] is not StepParameter.Reference => 3,
            _ => 2,
        };
    }
}
