//! Lua script management over MAVLink FTP: list / upload / download / delete in `APM/scripts`, and restart
//! the scripting engine (MAV_CMD_SCRIPTING, SCRIPTING_CMD_STOP_AND_RESTART) so changes take effect.

use mavlink::dialects::ardupilotmega::MavCmd;

use crate::commands::{CommandOutcome, Commands};
use crate::error::{CoreError, Result};
use crate::ftp::{DirEntry, EntryKind, FtpClient};
use crate::task::{Task, TaskCtx};

/// ArduPilot's script directory on the SD card.
pub const SCRIPTS_DIR: &str = "/APM/scripts";
/// SCRIPTING_CMD_STOP_AND_RESTART.
pub const SCRIPTING_CMD_STOP_AND_RESTART: f32 = 3.0;

/// Lua scripts on the vehicle.
#[derive(Clone)]
pub struct ScriptManager {
    ftp: FtpClient,
    dir: String,
}

fn check_name(name: &str) -> Result<()> {
    let ok = !name.is_empty()
        && name.len() <= 64
        && name.ends_with(".lua")
        && !name.contains(['/', '\\', '\0'])
        && name != ".lua";
    if ok {
        Ok(())
    } else {
        Err(CoreError::InvalidArgument(format!(
            "bad script name {name:?} (want NAME.lua)"
        )))
    }
}

impl ScriptManager {
    /// Manager for `APM/scripts`.
    pub fn new(ftp: FtpClient) -> Self {
        Self::with_dir(ftp, SCRIPTS_DIR)
    }

    /// Manager for another directory (e.g. `/APM/scripts/modules`).
    pub fn with_dir(ftp: FtpClient, dir: &str) -> Self {
        ScriptManager {
            ftp,
            dir: dir.trim_end_matches('/').to_string(),
        }
    }

    /// Directory managed.
    pub fn dir(&self) -> &str {
        &self.dir
    }

    fn path(&self, name: &str) -> Result<String> {
        check_name(name)?;
        Ok(format!("{}/{name}", self.dir))
    }

    /// `.lua` files in the directory (missing directory ⇒ empty list) (blocking).
    pub fn list_blocking(&self, ctx: &TaskCtx) -> Result<Vec<DirEntry>> {
        match self.ftp.list_blocking(ctx, &self.dir) {
            Ok(v) => Ok(v
                .into_iter()
                .filter(|e| e.kind == EntryKind::File && e.name.ends_with(".lua"))
                .collect()),
            Err(CoreError::Ftp(m)) if m.contains("not found") => Ok(Vec::new()),
            Err(e) => Err(e),
        }
    }

    /// Upload (create/overwrite) a script, creating the directory if needed (blocking).
    pub fn upload_blocking(&self, ctx: &TaskCtx, name: &str, source: &[u8]) -> Result<()> {
        let path = self.path(name)?;
        // make APM/scripts (and parents); "exists" errors are fine
        let mut acc = String::new();
        for part in self.dir.split('/').filter(|p| !p.is_empty()) {
            acc.push('/');
            acc.push_str(part);
            match self.ftp.mkdir_blocking(ctx, &acc) {
                Ok(()) => {}
                Err(CoreError::Ftp(m)) if m.contains("exists") => {}
                Err(e) => log::debug!("mkdir {acc}: {e}"),
            }
        }
        self.ftp.write_file_blocking(ctx, &path, source)?;
        // verify by CRC
        let crc = self.ftp.crc32_blocking(ctx, &path)?;
        if crc != crate::ftp::crc32_of(source) {
            return Err(CoreError::Ftp(format!(
                "CRC mismatch after uploading {name}"
            )));
        }
        Ok(())
    }

    /// Download a script (blocking).
    pub fn download_blocking(&self, ctx: &TaskCtx, name: &str) -> Result<Vec<u8>> {
        self.ftp.read_file_blocking(ctx, &self.path(name)?)
    }

    /// Delete a script (blocking).
    pub fn delete_blocking(&self, ctx: &TaskCtx, name: &str) -> Result<()> {
        self.ftp.remove_blocking(ctx, &self.path(name)?)
    }

    /// Task wrapper.
    pub fn list(&self) -> Task<Vec<DirEntry>> {
        let me = self.clone();
        Task::spawn("scripts-list", move |ctx| me.list_blocking(ctx))
    }

    /// Task wrapper.
    pub fn upload(&self, name: &str, source: Vec<u8>) -> Task<()> {
        let (me, n) = (self.clone(), name.to_string());
        Task::spawn("scripts-upload", move |ctx| {
            me.upload_blocking(ctx, &n, &source)
        })
    }

    /// Task wrapper.
    pub fn download(&self, name: &str) -> Task<Vec<u8>> {
        let (me, n) = (self.clone(), name.to_string());
        Task::spawn("scripts-download", move |ctx| me.download_blocking(ctx, &n))
    }

    /// Task wrapper.
    pub fn delete(&self, name: &str) -> Task<()> {
        let (me, n) = (self.clone(), name.to_string());
        Task::spawn("scripts-delete", move |ctx| me.delete_blocking(ctx, &n))
    }
}

/// Restart the Lua scripting engine (reloads all scripts).
pub fn restart_scripting(commands: &Commands) -> Task<CommandOutcome> {
    commands.long(
        MavCmd::MAV_CMD_SCRIPTING,
        [SCRIPTING_CMD_STOP_AND_RESTART, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{FakeConfig, conn_pair};
    use std::time::Duration;

    const T: Duration = Duration::from_secs(30);

    #[test]
    fn list_upload_download_delete_restart() {
        let (conn, fake) = conn_pair(FakeConfig::default());
        let sm = ScriptManager::new(FtpClient::new(conn.clone()));
        assert_eq!(sm.dir(), "/APM/scripts");
        assert!(sm.list().wait_timeout(T).unwrap().unwrap().is_empty());
        let src =
            b"function update() gcs:send_text(6, 'hi') return update, 1000 end\nreturn update()\n"
                .repeat(10);
        sm.upload("hello.lua", src.clone())
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        sm.upload("other.lua", b"return".to_vec())
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        fake.with_state(|s| {
            s.files
                .insert("/APM/scripts/readme.txt".into(), b"x".to_vec())
        });
        let names: Vec<String> = sm
            .list()
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .into_iter()
            .map(|e| e.name)
            .collect();
        assert_eq!(
            names,
            vec!["hello.lua".to_string(), "other.lua".to_string()]
        );
        assert_eq!(
            sm.download("hello.lua").wait_timeout(T).unwrap().unwrap(),
            src
        );
        sm.delete("other.lua").wait_timeout(T).unwrap().unwrap();
        assert!(!fake.state().files.contains_key("/APM/scripts/other.lua"));
        assert!(sm.delete("other.lua").wait_timeout(T).unwrap().is_err());
        for bad in ["", "x.txt", "../x.lua", "a/b.lua", ".lua"] {
            assert!(
                sm.upload(bad, vec![]).wait_timeout(T).unwrap().is_err(),
                "{bad}"
            );
        }
        let out = restart_scripting(&Commands::new(conn, None))
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(
            out.result,
            mavlink::dialects::ardupilotmega::MavResult::MAV_RESULT_ACCEPTED
        );
        assert!(
            fake.state()
                .commands
                .iter()
                .any(|c| c.command == MavCmd::MAV_CMD_SCRIPTING && c.param1 == 3.0)
        );
    }
}
