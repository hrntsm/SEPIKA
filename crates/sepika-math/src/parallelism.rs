//! 解析全体の並列度設定（プロセスグローバル）。
//! 既定は [`Parallelism::Deterministic`]（単一スレッド・ビット一致）。

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

/// 解析に使うスレッド数の指定。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parallelism {
    /// 単一スレッド（既定）。同一入力でビット一致の再現性を保証する。
    Deterministic,
    /// 使用可能な全コアを使う。
    Auto,
    /// スレッド数を明示指定する（0 は `Auto`、1 は `Deterministic` と同義）。
    Threads(usize),
}

impl Parallelism {
    /// スレッド数の整数入力から変換する（0=自動、1=単一、n=固定）。
    pub fn from_threads(n: usize) -> Self {
        match n {
            0 => Parallelism::Auto,
            1 => Parallelism::Deterministic,
            n => Parallelism::Threads(n),
        }
    }
}

/// 内部表現: 1=Deterministic、0=Auto、n>1=Threads(n)。
static PAR: AtomicUsize = AtomicUsize::new(1);

#[allow(clippy::type_complexity)]
static POOL: OnceLock<Mutex<Option<(usize, Arc<rayon::ThreadPool>)>>> = OnceLock::new();

/// 並列度を設定し、faer のグローバル並列設定へ即時反映する。
pub fn set_parallelism(p: Parallelism) {
    let v = match p {
        _ if cfg!(target_arch = "wasm32") => 1,
        Parallelism::Deterministic => 1,
        Parallelism::Auto => 0,
        Parallelism::Threads(n) => n,
    };
    PAR.store(v, Ordering::Relaxed);
    apply_to_faer();
}

/// 現在の並列度設定を返す。
pub fn parallelism() -> Parallelism {
    match PAR.load(Ordering::Relaxed) {
        1 => Parallelism::Deterministic,
        0 => Parallelism::Auto,
        n => Parallelism::Threads(n),
    }
}

/// 並列実行が有効か（バッチ API が rayon 経路を使うかどうかの判定）。
pub fn is_parallel() -> bool {
    !matches!(parallelism(), Parallelism::Deterministic)
}

/// 現在の設定で使うスレッド数の実効値を返す。
pub fn effective_threads() -> usize {
    match parallelism() {
        Parallelism::Deterministic => 1,
        Parallelism::Auto => std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1),
        Parallelism::Threads(n) => n.max(1),
    }
}

/// 現在の設定を faer のグローバル並列設定へ反映する。
pub fn apply_to_faer() {
    let par = match parallelism() {
        Parallelism::Deterministic => faer::Par::Seq,
        #[cfg(target_arch = "wasm32")]
        _ => faer::Par::Seq,
        #[cfg(not(target_arch = "wasm32"))]
        Parallelism::Auto => faer::Par::rayon(0),
        #[cfg(not(target_arch = "wasm32"))]
        Parallelism::Threads(n) => faer::Par::rayon(n),
    };
    faer::set_global_parallelism(par);
}

/// 設定された並列度のスレッドプール上でクロージャを実行する。
/// `Deterministic` では呼び出し元スレッドでそのまま実行する。
pub fn run<R: Send>(f: impl FnOnce() -> R + Send) -> R {
    match parallelism() {
        Parallelism::Deterministic | Parallelism::Auto => f(),
        Parallelism::Threads(n) => {
            let mutex = POOL.get_or_init(|| Mutex::new(None));
            let pool = {
                let mut guard = mutex.lock().expect("並列プールのロックに失敗");
                match guard.as_ref() {
                    Some((threads, pool)) if *threads == n => Arc::clone(pool),
                    _ => {
                        let pool = Arc::new(
                            rayon::ThreadPoolBuilder::new()
                                .num_threads(n)
                                .build()
                                .expect("rayon スレッドプールの構築に失敗"),
                        );
                        *guard = Some((n, Arc::clone(&pool)));
                        pool
                    }
                }
            };
            pool.install(f)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // 並列度設定はプロセスグローバルのため、順序依存を避けて1テストに集約する。
    #[test]
    fn test_parallelism_roundtrip_and_run() {
        assert_eq!(parallelism(), Parallelism::Deterministic);
        assert!(!is_parallel());

        set_parallelism(Parallelism::Auto);
        assert_eq!(parallelism(), Parallelism::Auto);
        assert!(is_parallel());

        set_parallelism(Parallelism::Threads(2));
        assert_eq!(parallelism(), Parallelism::Threads(2));
        let n = run(rayon::current_num_threads);
        assert_eq!(n, 2);

        assert_eq!(Parallelism::from_threads(0), Parallelism::Auto);
        assert_eq!(Parallelism::from_threads(1), Parallelism::Deterministic);
        assert_eq!(Parallelism::from_threads(4), Parallelism::Threads(4));
        set_parallelism(Parallelism::Threads(1));
        assert_eq!(parallelism(), Parallelism::Deterministic);

        set_parallelism(Parallelism::Deterministic);
        assert!(!is_parallel());
    }
}
