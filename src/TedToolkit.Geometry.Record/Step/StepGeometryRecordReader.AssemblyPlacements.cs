// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts frame and its operator attributes in solidcore-record/src/step/product.rs.

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    internal void ValidateAssemblyPlacement(ulong id, double lengthFactor)
    {
        var entity = Entity(id);
        var dimension = entity.Name == "AXIS2_PLACEMENT_2D" ? 2 : 3;
        var space = new Space(dimension, new(lengthFactor, lengthFactor, lengthFactor), new(1, 1, 1));
        if (entity.Name is "AXIS2_PLACEMENT_2D" or "AXIS2_PLACEMENT_3D")
        {
            _ = ReadPlacement(id, space);
            return;
        }

        var nonUniform = entity.Name == "CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM";
        if (!nonUniform && entity.Name != "CARTESIAN_TRANSFORMATION_OPERATOR_3D")
            throw new StepGeometryDataException(id, "Expected an axis placement or a three-dimensional Cartesian operator.");

        var parameters = entity.Parameters;
        var withDescription = nonUniform ? 9 : 7;
        // The parameter count distinguishes an unset first axis from an unset description.
        var first = parameters.ElementAtOrDefault(1) switch
        {
            StepParameter.Reference => 1,
            StepParameter.Omitted or StepParameter.Derived when parameters.Length + 1 == withDescription => 1,
            _ when parameters.Length == withDescription + 1 && parameters[2] is not StepParameter.Reference => 3,
            _ => 2,
        };

        ValidateDirection(first, "operator axis1");
        ValidateDirection(first + 1, "operator axis2");
        _ = ReadPoint(ReferenceAt(entity, first + 2, "operator origin"), space);
        ValidateScale(first + 3, "operator scale");
        ValidateDirection(first + 4, "operator axis3");
        if (nonUniform)
        {
            ValidateScale(first + 5, "operator scale2");
            ValidateScale(first + 6, "operator scale3");
        }

        void ValidateDirection(int index, string role)
        {
            var value = parameters.ElementAtOrDefault(index);
            if (value is not (null or StepParameter.Omitted or StepParameter.Derived))
                _ = ReadDirection(Reference(id, value, role));
        }

        void ValidateScale(int index, string role)
        {
            var value = parameters.ElementAtOrDefault(index);
            if (value is null or StepParameter.Omitted or StepParameter.Derived)
                return;
            if (value.AsNumber() is not double scale || scale == 0 || Math.Abs(scale) >= CoordinateLimit)
                throw new StepGeometryDataException(id, $"The {role} must be a finite nonzero number with magnitude below {CoordinateLimit:R}.");
        }
    }
}
