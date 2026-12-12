using System.Reflection;

namespace vnavmesh.Build.Custom.Editor;

internal static class DraftOverrides<TDraft, TRuntime>
{
    private static readonly (FieldInfo Draft, FieldInfo Runtime)[] Bindings =
    [
        .. typeof(TDraft)
           .GetFields(BindingFlags.Public | BindingFlags.Instance)
           .Select(field => (field, typeof(TRuntime).GetField(field.Name) ?? throw new MissingFieldException(typeof(TRuntime).Name, field.Name)))
    ];

    public static void Apply(TDraft draft, TRuntime runtime)
    {
        foreach (var (source, target) in Bindings)
            if (source.GetValue(draft) is { } value)
                target.SetValue(runtime, value);
    }

    public static void Capture(TDraft draft, TRuntime runtime, TRuntime defaults)
    {
        foreach (var (target, source) in Bindings)
        {
            var value = source.GetValue(runtime);
            if (!Equals(value, source.GetValue(defaults)))
                target.SetValue(draft, value);
        }
    }
}
