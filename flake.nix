{
  description = "mc-panda: flakoboros and superbuild flake for working with the mc-panda robot module";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";
  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkMcRtcModule inputs (
      { lib, ... }:
      {
        mc-rtc-nix = {
        };
        # mc-rtc-nix.with-ros = false;
        mc-rtc-superbuild =
          { pkgs, ... }:
          {
            enable = true;
            project.pname = "";
            configurations = {
              mc-panda-minimal = {
                extends = [ "minimal" ];
                runtime.apps = [ pkgs.mc-rtc-magnum ];
                devel.robots = [ pkgs.mc-panda ];
              };
            };
          };
        flakoboros = {
          overrideAttrs.mc-panda = {
            src = lib.cleanSource ./.;
          };
        };
      }
    );
}
