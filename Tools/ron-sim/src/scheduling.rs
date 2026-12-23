//! Linux per-thread scheduling for HIL only. Never request a real-time policy.
use anyhow::{Context, Result, ensure};
use std::env;

#[derive(Clone, Copy, Debug, Default)]
pub struct Scheduling {
    nice: Option<i32>,
    // Physics first, serial receiver second.
    cores: Option<[usize; 2]>,
}

impl Scheduling {
    pub fn from_env() -> Result<Self> {
        fn setting(k: &str) -> Result<Option<String>> {
            env::var_os(k)
                .map(|v| v.into_string().map_err(|_| anyhow::anyhow!("invalid {k}")))
                .transpose()
        }
        Self::parse(
            setting("RON_HIL_NICE")?.as_deref(),
            setting("RON_HIL_CPUS")?.as_deref(),
        )
    }

    fn parse(nice: Option<&str>, cpus: Option<&str>) -> Result<Self> {
        let nice = nice.map(str::parse::<i32>).transpose()?;
        if let Some(n) = nice {
            ensure!((-10..=0).contains(&n), "RON_HIL_NICE must be -10 through 0");
        }
        let cores = if let Some(s) = cpus {
            let (a, b) = s
                .split_once(',')
                .context("RON_HIL_CPUS must be physics,receiver")?;
            let pair = [a.parse::<usize>()?, b.parse::<usize>()?];
            ensure!(
                pair[0] != pair[1] && pair.iter().all(|&x| x < libc::CPU_SETSIZE as usize),
                "invalid CPU pair"
            );
            Some(pair)
        } else {
            None
        };
        Ok(Self { nice, cores })
    }

    pub fn apply(self, receiver: bool) -> Result<()> {
        if let Some(pair) = self.cores {
            let cpu = pair[usize::from(receiver)];
            // SAFETY: cpu was range checked; all pointers cover one cpu_set_t.
            // PID zero selects only the calling thread on Linux.
            unsafe {
                let mut mask: libc::cpu_set_t = std::mem::zeroed();
                let bytes = std::mem::size_of_val(&mask);
                if libc::sched_getaffinity(0, bytes, &mut mask) != 0 {
                    return Err(std::io::Error::last_os_error().into());
                }
                ensure!(libc::CPU_ISSET(cpu, &mask), "CPU {cpu} outside allowed set");
                libc::CPU_ZERO(&mut mask);
                libc::CPU_SET(cpu, &mut mask);
                if libc::sched_setaffinity(0, bytes, &mask) != 0 {
                    return Err(std::io::Error::last_os_error().into());
                }
            }
        }
        if let Some(n) = self.nice {
            // SAFETY: PRIO_PROCESS with ID zero affects this thread only.
            if unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, n) } != 0 {
                return Err(std::io::Error::last_os_error())
                    .context("setting HIL priority requires an appropriate nice limit");
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn settings_are_bounded() {
        let empty = Scheduling::parse(None, None).unwrap();
        assert!(empty.nice.is_none() && empty.cores.is_none());
        assert_eq!(
            Scheduling::parse(Some("-10"), Some("5,4")).unwrap().cores,
            Some([5, 4])
        );
        for bad in ["-11", "2", "x"] {
            assert!(Scheduling::parse(Some(bad), None).is_err());
        }
        for bad in ["3,3", "-1,0", "1,999999", "1,2,3", "1"] {
            assert!(Scheduling::parse(None, Some(bad)).is_err());
        }
    }
}
