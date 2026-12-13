// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exports ordered assembly.rs occurrences through the existing AP242 writer.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public static partial class StepAssemblyWriter
{
    /// <summary>Writes a kernel assembly with a single STEP product definition for each distinct body or subassembly.</summary>
    /// <remarks>Product indices follow breadth-first discovery from the root. Empty, scaled and mirrored occurrences
    /// cannot be represented by this rigid assembly writer.</remarks>
    public static StepAssemblyExport Write(BrepAssembly assembly, StepHeader? header = null)
    {
        ArgumentNullException.ThrowIfNull(assembly);
        var indices = new Dictionary<object, int>(ReferenceEqualityComparer.Instance) { [assembly] = 0 };
        var definitions = new List<object> { assembly };
        var products = new List<StepAssemblyProduct>();
        for (var i = 0; i < definitions.Count; i++)
        {
            if (definitions[i] is Brep body)
            {
                products.Add(new(string.Empty, [new(BrepConverter.ToRecordWithRadialUses(body))]));
                continue;
            }

            var owner = (BrepAssembly)definitions[i];
            var instances = owner.Instances;
            var children = ImmutableArray.CreateBuilder<StepProductOccurrence>(instances.Length);
            foreach (var instance in instances)
            {
                var component = (object?)instance.Assembly ?? instance.Body ??
                    throw new ArgumentException("A STEP occurrence requires a component.", nameof(assembly));
                if (instance.Mirrored || instance.Scale != new Vector3d(1, 1, 1))
                    throw new ArgumentException("A STEP assembly occurrence must be unscaled and unmirrored.", nameof(assembly));
                if (!indices.TryGetValue(component, out var index))
                {
                    index = definitions.Count;
                    indices.Add(component, index);
                    definitions.Add(component);
                }
                var frame = instance.Placement;
                children.Add(new(index, new(frame.Origin, frame.XAxis, frame.YAxis, frame.ZAxis), instance.Name ?? string.Empty));
            }
            products.Add(new(owner.Name ?? string.Empty, Children: children.MoveToImmutable()));
        }
        return Write(products.ToArray(), 0, header);
    }
}
