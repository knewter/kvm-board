{
  description = "Pinned CLI toolchain for the kvm-board PCB pipeline";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
  };

  outputs =
    { self, nixpkgs }:
    let
      inherit (nixpkgs) lib;
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forAllSystems = f: lib.genAttrs systems (system: f (import nixpkgs { inherit system; }));
      optionalPkgs =
        pkgs: names:
        builtins.filter (pkg: pkg != null) (
          map (name: if builtins.hasAttr name pkgs then builtins.getAttr name pkgs else null) names
        );
      toolPackages =
        pkgs:
        [
          pkgs.kicad-small
          pkgs.jq
          pkgs.git
          pkgs.openscad
          pkgs.perl
          pkgs.rustup
          pkgs.pkg-config
        ]
        ++ optionalPkgs pkgs [
          "mise"
          "uv"
        ];
    in
    {
      devShells = forAllSystems (
        pkgs:
        let
          packages = toolPackages pkgs;
          shell = pkgs.mkShell {
            inherit packages;

            KICAD_NIX_PACKAGE = pkgs.kicad-small.name;

            shellHook = ''
              export KVM_BOARD_NIX_SHELL=1
              export KICAD_CLI="$(command -v kicad-cli)"
            '';
          };
        in
        {
          default = shell;
          kicad = shell;
        }
      );

      apps = forAllSystems (
        pkgs:
        let
          packages = toolPackages pkgs;
          toolPath = lib.makeBinPath packages;
          kicadCli = pkgs.writeShellScript "kvm-board-kicad-cli" ''
            export PATH="${toolPath}:$PATH"
            export KVM_BOARD_NIX_SHELL=1
            export KICAD_CLI="$(command -v kicad-cli)"
            exec kicad-cli "$@"
          '';
          pipelineZero = pkgs.writeShellScript "kvm-board-pipeline-zero" ''
            export PATH="${toolPath}:$PATH"
            export KVM_BOARD_NIX_SHELL=1
            export KICAD_CLI="$(command -v kicad-cli)"
            exec mise run pipeline:zero "$@"
          '';
        in
        {
          kicad-cli = {
            type = "app";
            program = "${kicadCli}";
          };
          pipeline-zero = {
            type = "app";
            program = "${pipelineZero}";
          };
        }
      );
    };
}
