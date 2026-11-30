import 'dart:io';

import 'package:code_assets/code_assets.dart';
import 'package:hooks/hooks.dart';
import 'package:native_toolchain_c/native_toolchain_c.dart';

/// Builds Recast Navigation (Recast, Detour, DetourCrowd, DetourTileCache,
/// from `src/recast/`) and just_recast's C layer (`src/jr/`) into one
/// bundled library, `just_recast`.
///
/// Nothing is built unless the app asks for it in its own pubspec, so an app
/// that has just_recast only as a dependency of a dependency neither compiles
/// nor ships it:
///
/// ```yaml
/// hooks:
///   user_defines:
///     just_recast:
///       build: true
/// ```
///
/// Without it `Recast.isAvailable` is false and says why.
void main(List<String> args) async {
  await build(args, (input, output) async {
    if (!input.config.buildCodeAssets) return;
    if (input.userDefines['build'] != true) return;
    final code = input.config.code;
    final os = code.targetOS;
    final root = input.packageRoot;
    final recast = root.resolve('src/recast/');
    const modules = ['Recast', 'Detour', 'DetourCrowd', 'DetourTileCache'];

    final sources = <String>[
      for (final m in modules)
        ...Directory.fromUri(recast.resolve('$m/Source/'))
            .listSync()
            .whereType<File>()
            .where((f) => f.path.endsWith('.cpp'))
            .map((f) => f.path),
      File.fromUri(root.resolve('src/jr/jr_capi.cpp')).path,
    ]..sort();

    final isMsvc = os == OS.windows;
    await CBuilder.library(
      name: 'just_recast',
      assetName: 'just_recast',
      sources: sources,
      includes: [
        for (final m in modules) Directory.fromUri(recast.resolve('$m/Include/')).path,
        Directory.fromUri(root.resolve('src/jr/')).path,
      ],
      defines: const {'JR_BUILD': null},
      flags: [
        if (isMsvc) ...['/GR-', '/fp:fast', '/wd4267', '/wd4244'],
        if (!isMsvc) ...['-fno-rtti', '-fno-exceptions', '-fvisibility=hidden'],
        if (os == OS.android) '-Wno-unused-command-line-argument',
      ],
      std: 'c++17',
      language: Language.cpp,
      libraries: [if (os == OS.android || os == OS.linux) 'm'],
      cppLinkStdLib: os == OS.android ? 'c++_static' : null,
      buildMode: BuildMode.release,
    ).run(input: input, output: output);
  });
}
