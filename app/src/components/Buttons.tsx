import { Pressable, StyleSheet, Text } from 'react-native';

export function PrimaryButton({
  label,
  disabled,
  onPress,
}: {
  label: string;
  disabled?: boolean;
  onPress: () => void;
}) {
  return (
    <Pressable
      disabled={disabled}
      style={({ pressed }) => [styles.primaryButton, pressed && styles.pressed]}
      onPress={onPress}
    >
      <Text style={styles.primaryLabel}>{label}</Text>
    </Pressable>
  );
}

export function ToolButton({
  label,
  glyph,
  disabled,
  onPress,
}: {
  label: string;
  glyph: string;
  disabled?: boolean;
  onPress: () => void;
}) {
  return (
    <Pressable
      disabled={disabled}
      onPress={onPress}
      style={({ pressed }) => [styles.toolButton, pressed && !disabled && styles.pressed]}
    >
      <Text style={[styles.toolGlyph, disabled && styles.toolDisabled]}>{glyph}</Text>
      <Text style={[styles.toolLabel, disabled && styles.toolDisabled]}>{label}</Text>
    </Pressable>
  );
}

const styles = StyleSheet.create({
  primaryButton: {
    minHeight: 54,
    borderRadius: 13,
    backgroundColor: '#0A84FF',
    alignItems: 'center',
    justifyContent: 'center',
  },
  primaryLabel: {
    color: 'white',
    fontSize: 17,
    lineHeight: 22,
    fontWeight: '600',
    includeFontPadding: false,
    textAlignVertical: 'center',
  },
  pressed: { opacity: 0.72 },
  toolButton: { minWidth: 54, height: 50, alignItems: 'center', justifyContent: 'center' },
  toolGlyph: { color: '#E9E9EB', fontSize: 23, lineHeight: 25 },
  toolLabel: { color: '#C4C5C9', fontSize: 11, marginTop: 2 },
  toolDisabled: { color: '#56575C' },
});
