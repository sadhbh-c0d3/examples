use std::{
    sync::Arc,
    thread::{self, JoinHandle},
};

pub struct Foo {
    pub val: String,
}

#[cfg(feature = "with_errors")]
pub fn foo() -> JoinHandle<String> {
    let foo = Foo {
        val: String::from("10"),
    };

    thread::spawn(|| foo.val.to_owned() + "1")
}

#[cfg(not(feature = "with_errors"))]
pub fn foo() -> JoinHandle<String> {
    let foo = Box::new(Foo {
        val: String::from("10"),
    });

    thread::spawn(move || foo.val.to_owned() + "1")
}

#[cfg(feature = "with_errors")]
pub fn bar() -> (JoinHandle<String>, JoinHandle<String>) {
    let foo = Box::new(Foo {
        val: String::from("10"),
    });

    (
        thread::spawn(move || foo.val.to_owned() + "1"),
        thread::spawn(move || foo.val.to_owned() + "2"),
    )
}

#[cfg(feature = "with_errors")]
pub fn bar() -> (JoinHandle<String>, JoinHandle<String>) {
    let foo = Rc::new(Foo {
        val: String::from("10"),
    });

    (
        thread::spawn({
            let r = foo.clone();
            move || r.val.to_owned() + "1"
        }),
        thread::spawn({
            let r = foo.clone();
            move || r.val.to_owned() + "2"
        }),
    )
}

#[cfg(not(feature = "with_errors"))]
pub fn bar() -> (JoinHandle<String>, JoinHandle<String>) {
    let foo = Arc::new(Foo {
        val: String::from("10"),
    });

    (
        thread::spawn({
            let r = foo.clone();
            move || r.val.to_owned() + "1"
        }),
        thread::spawn({
            let r = foo.clone();
            move || r.val.to_owned() + "2"
        }),
    )
}

pub struct Fuz {
    pub val: String,
    pub lab: String,
}

pub fn baz() -> (JoinHandle<String>, JoinHandle<String>) {
    let mut foo = Arc::new(Fuz {
        val: String::from("10"),
        lab: String::from("A"),
    });

    Arc::get_mut(&mut foo)
        .expect("Failed to mutate unique reference")
        .val += "0";
    (
        thread::spawn({
            let mut r = foo.clone();
            move || {
                if let Some(q) = Arc::get_mut(&mut r) {
                    q.val += "8";
                    q.lab += "A";
                }
                r.lab.to_owned() + r.val.as_str() + "1"
            }
        }),
        thread::spawn({
            let mut r = foo.clone();
            move || {
                // Note that only single thread may ever own last reference, meaning that
                // if get_mut() is successul, then current thread holds last reference, and
                // in such case no other thread can be calling get_mut() on that reference
                // because no other thread holds any reference to it.
                if let Some(q) = Arc::get_mut(&mut r) {
                    q.val += "9";
                    q.lab += "B";
                }
                r.lab.to_owned() + r.val.as_str() + "2"
            }
        }),
    )
}

pub fn baf() -> (JoinHandle<String>, JoinHandle<String>) {
    let foo = Arc::new(parking_lot::RwLock::new(Fuz {
        val: String::from("10"),
        lab: String::from("A"),
    }));

    foo.write().val += "0";
    (
        thread::spawn({
            let r = foo.clone();
            move || {
                // This is race condition - val and lab are updated
                // independently and not together this means that other thread
                // will read them inconsistent (one updated other old).
                r.write().val += "8";
                r.write().lab += "A";
                // This is another race condition - we have updated the lab and
                // val above, and now we're independently reading them, so other
                // thread could have changed them. Also we are not reading them
                // together, so one value can be older other will be newer.
                r.read().lab.to_owned() + r.read().val.as_str() + "1"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                r.write().val += "9";
                r.write().lab += "B";
                r.read().lab.to_owned() + r.read().val.as_str() + "2"
            }
        }),
    )
}

pub fn bak() -> (JoinHandle<String>, JoinHandle<String>) {
    let foo = Arc::new(parking_lot::RwLock::new(Fuz {
        val: String::from("10"),
        lab: String::from("A"),
    }));

    foo.write().val += "0";
    (
        thread::spawn({
            let r = foo.clone();
            move || {
                // This is thread serialization - we create single transaction
                // in which we update and then we read the values, and other
                // thread has to wait all that time.
                let mut g = r.write();
                g.val += "8";
                g.lab += "A";
                g.lab.to_owned() + g.val.as_str() + "1"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                let mut g = r.write();
                g.val += "9";
                g.lab += "B";
                g.lab.to_owned() + g.val.as_str() + "2"
            }
        }),
    )
}

pub fn bah() -> (
    JoinHandle<String>,
    JoinHandle<String>,
    JoinHandle<String>,
    JoinHandle<String>,
) {
    let foo = Arc::new(parking_lot::RwLock::new(Fuz {
        val: String::from("10"),
        lab: String::from("A"),
    }));

    foo.write().val += "0";
    (
        thread::spawn({
            let r = foo.clone();
            move || {
                let mut g = r.upgradable_read();
                g.with_upgraded(|g| {
                    g.val += "8";
                    g.lab += "A";
                });
                g.lab.to_owned() + g.val.as_str() + "1"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                // This is partial thread serialization - we still acquire
                // exclusive access for writing blocking other threads, however
                // we release exclusive read access before reading. Other threads
                // still have to wait if they need to write.
                let mut g = r.upgradable_read();
                g.with_upgraded(|g| {
                    g.val += "9";
                    g.lab += "B";
                });
                g.lab.to_owned() + g.val.as_str() + "2"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                // Readers will be allowed to enter in the moment when writer
                // threads finish writes. So before or after writer calls with_upgraded().
                let g = r.read();
                g.lab.to_owned() + g.val.as_str() + "3"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                let g = r.read();
                g.lab.to_owned() + g.val.as_str() + "4"
            }
        }),
    )
}

pub fn bag() -> (JoinHandle<String>, JoinHandle<String>, JoinHandle<String>, JoinHandle<String>) {
    let foo = Arc::new(arc_swap::ArcSwap::from_pointee(Fuz {
        val: String::from("10"),
        lab: String::from("A"),
    }));

    foo.rcu(|g| Fuz {
        val: g.val.clone() + "0",
        lab: g.lab.clone(),
    });
    (
        thread::spawn({
            let r = foo.clone();
            move || {
                // Read-Copy-Update: Retry until success:
                // read latest published value -> compute new value -> try to publish
                let v = r.rcu(|g| Fuz {
                    val: g.val.clone() + "8",
                    lab: g.lab.clone() + "A",
                });
                v.lab.to_owned() + v.val.as_str() + "1"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                // This is serialization of writers via busy-looping. This
                // writer will "wait" by retrying. Each retry should bring it
                // closer to success, however it won't necessarily be first
                // attempt, thus on high level this thread is waiting for other
                // thread to "finish write". We don't actually wait for finish,
                // because both threads try to write, however only one succeeds,
                // so the ones that failed logically queued behind the one that
                // succeeded. This is serialisation implied from bebaviour and
                // not actual locks. Benefit of RCU is that readers are never
                // waiting, and they always get instant access to latest published
                // value unlike in case of upgradeable_read() case, where one
                // writer would block everyone. RCU enables massive parallelism
                // at the cost of copy. Note though, that immutable data does
                // not need to be copied if it's stored in Box/Arc field.
                let v = r.rcu(|g| Fuz {
                    val: g.val.clone() + "9",
                    lab: g.lab.clone() + "B",
                });
                v.lab.to_owned() + v.val.as_str() + "2"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                // Readers never block, and are always allowed to load latest
                // published value.
                let v = r.load_full();
                v.lab.to_owned() + v.val.as_str() + "3"
            }
        }),
        thread::spawn({
            let r = foo.clone();
            move || {
                let v = r.load_full();
                v.lab.to_owned() + v.val.as_str() + "4"
            }
        }),
    )
}

#[cfg(test)]
mod test {
    use super::*;
    use std::{assert_eq, println};

    #[test]
    fn test_foo() {
        let h = foo();
        let res = h.join().expect("Thread failed to join");
        assert_eq!(res, "101");
    }

    #[test]
    fn test_bar() {
        let (h1, h2) = bar();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        assert_eq!(res1, "101");
        assert_eq!(res2, "102");
    }

    #[test]
    fn test_baz() {
        let (h1, h2) = baz();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        let outcome = (res1.as_str(), res2.as_str());
        println!("baz: outcome={:?}", outcome);
        let expected_any_of = [
            ("A1001", "A1002"),
            ("A1001", "AB10092"),
            ("AA10081", "A1002"),
        ];
        assert!(expected_any_of.contains(&outcome));
    }

    #[test]
    fn test_baf() {
        let (h1, h2) = baf();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        let outcome = (res1.as_str(), res2.as_str());
        println!("baz: outcome={:?}", outcome);

        #[rustfmt::skip]
        let expected_h1 = [
            "A1001", "A10081", "A10091", "A100891", "A100981",
            "AA1001", "AA10081", "AA10091", "AA100891", "AA100981",
            "AB1001", "AB10081", "AB10091", "AB100891", "AB100981",
            "AAB1001", "AAB10081", "AAB10091", "AAB100891", "AAB100981",
            "ABA1001", "ABA10081", "ABA10091", "ABA100891", "ABA100981",
        ];

        #[rustfmt::skip]
        let expected_h2 = [
            "A1002", "A10082", "A10092", "A100892", "A100982",
            "AA1002", "AA10082", "AA10092", "AA100892", "AA100982",
            "AB1002", "AB10082", "AB10092", "AB100892", "AB100982",
            "AAB1002", "AAB10082", "AAB10092", "AAB100892", "AAB100982",
            "ABA1002", "ABA10082", "ABA10092", "ABA100892", "ABA100982",
        ];

        assert!(
            expected_h1.contains(&res1.as_str()) && expected_h2.contains(&res2.as_str()),
            "unexpected baf outcome: {:?}",
            outcome
        );
    }

    #[test]
    fn test_bak() {
        let (h1, h2) = bak();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        let expected_any_of = [("ABA100981", "AB10092"), ("AA10081", "AAB100892")];
        let outcome = (res1.as_str(), res2.as_str());
        println!("baz: outcome={:?}", outcome);
        assert!(expected_any_of.contains(&outcome));
    }

    #[test]
    fn test_bah() {
        let (h1, h2, h3, h4) = bah();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        let res3 = h3.join().expect("Thread 3 failed to join");
        let res4 = h4.join().expect("Thread 4 failed to join");
        let outcome = (
            res1.as_str(),
            res2.as_str(),
            res3.as_str(),
            res4.as_str(),
        );
        println!("bah: outcome={:?}", outcome);

        let valid_w1 = ["AA10081", "AAB100891", "ABA100981"];
        let valid_w2 = ["AB10092", "AAB100892", "ABA100982"];
        let valid_r3 = [
            "A1003",
            "AA10083",
            "AB10093",
            "AAB100893",
            "ABA100983",
        ];
        let valid_r4 = [
            "A1004",
            "AA10084",
            "AB10094",
            "AAB100894",
            "ABA100984",
        ];

        assert!(valid_w1.contains(&outcome.0), "unexpected res1: {}", outcome.0);
        assert!(valid_w2.contains(&outcome.1), "unexpected res2: {}", outcome.1);
        assert!(valid_r3.contains(&outcome.2), "unexpected res3: {}", outcome.2);
        assert!(valid_r4.contains(&outcome.3), "unexpected res4: {}", outcome.3);

        // Enforce order when both writers finish before a thread reads
        if outcome.0 == "AAB100891" {
            assert_eq!(outcome.1, "AAB100892");
        }
        if outcome.1 == "ABA100982" {
            assert_eq!(outcome.0, "ABA100981");
        }
    }

    #[test]
    fn test_bag() {
        let (h1, h2, h3, h4) = bag();
        let res1 = h1.join().expect("Thread 1 failed to join");
        let res2 = h2.join().expect("Thread 2 failed to join");
        let res3 = h3.join().expect("Thread 3 failed to join");
        let res4 = h4.join().expect("Thread 4 failed to join");
        let outcome = (
            res1.as_str(),
            res2.as_str(),
            res3.as_str(),
            res4.as_str(),
        );
        println!("bag: outcome={:?}", outcome);

        // `rcu` returns the previous snapshot that was replaced on commit
        let valid_w1 = ["A1001", "AB10091"];
        let valid_w2 = ["A1002", "AA10082"];
        let valid_r3 = [
            "A1003",
            "AA10083",
            "AB10093",
            "AAB100893",
            "ABA100983",
        ];
        let valid_r4 = [
            "A1004",
            "AA10084",
            "AB10094",
            "AAB100894",
            "ABA100984",
        ];

        assert!(valid_w1.contains(&outcome.0), "unexpected res1: {}", outcome.0);
        assert!(valid_w2.contains(&outcome.1), "unexpected res2: {}", outcome.1);
        assert!(valid_r3.contains(&outcome.2), "unexpected res3: {}", outcome.2);
        assert!(valid_r4.contains(&outcome.3), "unexpected res4: {}", outcome.3);

        // At least one writer must have seen the initial "A100" snapshot
        assert!(
            outcome.0 == "A1001" || outcome.1 == "A1002",
            "expected one writer to replace initial A100 snapshot, got {:?}",
            outcome
        );
    }
}
