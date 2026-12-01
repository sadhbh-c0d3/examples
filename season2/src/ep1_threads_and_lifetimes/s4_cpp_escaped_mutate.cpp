#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <print>
#include <shared_mutex>
#include <string>
#include <thread>

#define NOINLINE __attribute__((noinline))

void context_switch() {
    using namespace std::chrono_literals;
    std::this_thread::sleep_for(50ms);
}

struct Foo {
    std::string val;
};

NOINLINE std::thread foo_bad() {
    Foo const foo{"10"};
    return std::thread([&]() {
        context_switch();
        std::print(stdout, "foo: val={}\n", foo.val + "1");
    });
}

NOINLINE std::thread foo() {
    Foo const foo{"10"};
    return std::thread([val = std::move(foo.val)]() {
        context_switch();
        std::print(stdout, "foo: val={}\n", val + "1");
    });
}

NOINLINE std::tuple<std::thread, std::thread> bar_bad() {
    Foo const foo{"10"};

    return {std::thread([val = std::move(foo.val)]() {
                context_switch();
                std::print(stdout, "bar: val={}\n", val + "1");
            }),
            std::thread([val = std::move(foo.val)]() {
                context_switch();
                std::print(stdout, "bar: val={}\n", val + "2");
            })};
}

NOINLINE std::tuple<std::thread, std::thread> bar() {
    auto const foo = std::make_shared<Foo>("10");

    return {std::thread([=]() {
                context_switch();
                std::print(stdout, "bar: val={}\n", foo->val + "1");
            }),
            std::thread([=]() {
                context_switch();
                std::print(stdout, "bar: val={}\n", foo->val + "2");
            })};
}

struct Fuz {
    std::string val;
    std::string lab;
};

NOINLINE std::tuple<std::thread, std::thread, std::shared_ptr<Fuz>> baz_bad() {
    auto foo = std::make_shared<Fuz>("10", "A");

    return {std::thread([=]() {
                context_switch();
                foo->val += "8";
                foo->lab += "A";
                std::print(stdout, "baz: val={}\n", foo->val + "1");
            }),
            std::thread([=]() {
                context_switch();
                foo->val += "9";
                foo->lab += "B";
                std::print(stdout, "baz: val={}\n", foo->val + "2");
            }),
            foo};
}

struct FuzMutex {
    Fuz fuz;
    std::mutex m{};
};

NOINLINE std::tuple<std::thread, std::thread, std::shared_ptr<FuzMutex>>
baz_sync() {
    auto foo = std::make_shared<FuzMutex>(Fuz{"10", "A"});

    return {std::thread([=]() {
                context_switch();
                std::scoped_lock lk{foo->m};
                foo->fuz.val += "8";
                foo->fuz.lab += "A";
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "1");
            }),
            std::thread([=]() {
                context_switch();
                std::scoped_lock lk{foo->m};
                foo->fuz.val += "9";
                foo->fuz.lab += "B";
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "2");
            }),
            foo};
}

struct FuzRwLock {
    Fuz fuz;
    std::shared_mutex m{};
};

NOINLINE std::tuple<std::thread, std::thread, std::thread, std::thread, std::shared_ptr<FuzRwLock>>
baz_rw() {
    auto foo = std::make_shared<FuzRwLock>(Fuz{"10", "A"});

    return {std::thread([=]() {
                context_switch();
                {
                    std::unique_lock lk{foo->m};
                    foo->fuz.val += "8";
                    foo->fuz.lab += "A";
                }
                std::shared_lock lk{foo->m};
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "1");
            }),
            std::thread([=]() {
                {
                    std::unique_lock lk{foo->m};
                    foo->fuz.val += "9";
                    foo->fuz.lab += "B";
                }
                context_switch();
                std::shared_lock lk{foo->m};
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "2");
            }),
            std::thread([=]() {
                context_switch();
                std::shared_lock lk{foo->m};
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "3");
            }),
            std::thread([=]() {
                std::shared_lock lk{foo->m};
                context_switch();
                std::print(stdout, "baz: val={}\n", foo->fuz.val + "4");
            }),
            foo};
}

/// @brief Portable atomic shared_ptr
/// @note On macOS std::atomic<std::shared_ptr<T>> is not implemented.
class FuzSwap {
  public:
    FuzSwap(std::shared_ptr<Fuz const> fuz) : m_fuz{std::move(fuz)} {}

    ~FuzSwap() = default;

    FuzSwap(FuzSwap const &other) {
        std::shared_lock lk{other.m_mutex};
        m_fuz = other.m_fuz;
    }

    FuzSwap &operator=(FuzSwap const &other) {
        if (this == &other) {
            return *this;
        }
        std::scoped_lock lk{m_mutex, other.m_mutex};
        m_fuz = other.m_fuz;
        return *this;
    }

    FuzSwap(FuzSwap &&other) {
        std::unique_lock lk{other.m_mutex};
        m_fuz = std::move(other.m_fuz);
    }

    FuzSwap &operator=(FuzSwap &&other) {
        if (this == &other) {
            return *this;
        }
        std::scoped_lock lk{m_mutex, other.m_mutex};
        m_fuz = std::move(other.m_fuz);
        return *this;
    }

    std::shared_ptr<Fuz const> load() const {
        std::shared_lock lk{m_mutex};
        return m_fuz;
    }

    bool compare_exchange(std::shared_ptr<Fuz const> expected,
                          std::shared_ptr<Fuz const> fuz) {
        std::unique_lock lk{m_mutex};
        if (expected != m_fuz) {
            return false;
        }
        m_fuz = std::move(fuz);
        return true;
    }

  private:
    std::shared_ptr<Fuz const> m_fuz;
    // We use shared_mutex for demonstration purposes.
    // To obtain more atomic behaviour a spin-lock would be more appropriate.
    std::shared_mutex mutable m_mutex;
};

NOINLINE std::tuple<std::thread, std::thread, std::thread, std::thread,
                    std::shared_ptr<FuzSwap>>
baz_swap() {
    auto foo =
        std::make_shared<FuzSwap>(std::make_shared<Fuz const>("10", "A"));

    return {std::thread([=]() {
                context_switch();
                for (;;) {
                    auto fuz = foo->load();
                    auto new_fuz =
                        std::make_shared<Fuz>(fuz->val + "8", fuz->lab + "A");
                    if (foo->compare_exchange(fuz, new_fuz)) {
                        std::print(stdout, "baz: val={}\n", fuz->val + "1");
                        break;
                    }
                }
            }),
            std::thread([=]() {
                for (;;) {
                    auto fuz = foo->load();
                    auto new_fuz =
                        std::make_shared<Fuz>(fuz->val + "9", fuz->lab + "B");
                    context_switch();
                    if (foo->compare_exchange(fuz, new_fuz)) {
                        std::print(stdout, "baz: val={}\n", fuz->val + "2");
                        break;
                    }
                }
            }),
            std::thread([=]() {
                context_switch();
                auto fuz = foo->load();
                std::print(stdout, "baz: val={}\n", fuz->val + "3");
            }),
            std::thread([=]() {
                auto fuz = foo->load();
                context_switch();
                std::print(stdout, "baz: val={}\n", fuz->val + "4");
            }),
            foo};
}

void test_foo() {
    // Use after free - value on local stack frame referenced by thread
    auto h_bad = foo_bad();
    h_bad.join();

    // Correct - value moved into thread
    auto h = foo();
    h.join();
}

void test_bar() {
    // Use of value moved into other thread
    auto [h_bad_1, h_bad_2] = bar_bad();
    h_bad_1.join();
    h_bad_2.join();

    // Correct - value moved onto heap and shared
    auto [h_1, h_2] = bar();
    h_1.join();
    h_2.join();
}

void test_baz() {
    // Race condition
    auto [h_bad_1, h_bad_2, foo_bad] = baz_bad();
    h_bad_1.join();
    h_bad_2.join();

    std::print(stdout, "baz(bad): foo.val={}, foo.lab={}\n", foo_bad->val,
               foo_bad->lab);

    // Access fully serialized
    auto [h_1, h_2, foo] = baz_sync();
    h_1.join();
    h_2.join();

    std::print(stdout, "baz(sync): foo.val={}, foo.lab={}\n", foo->fuz.val,
               foo->fuz.lab);

    // Access serialized on writes, permits parallel reads
    auto [h_rw_1, h_rw_2, h_rw_3, h_rw_4, foo_rw] = baz_rw();
    h_rw_1.join();
    h_rw_2.join();
    h_rw_3.join();
    h_rw_4.join();

    std::print(stdout, "baz(rw): foo.val={}, foo.lab={}\n", foo_rw->fuz.val,
               foo_rw->fuz.lab);

    // Access fully parallel
    auto [h_swap_1, h_swap_2, h_swap_3, h_swap_4, foo_swap] = baz_swap();
    h_swap_1.join();
    h_swap_2.join();
    h_swap_3.join();
    h_swap_4.join();

    auto fuz = foo_swap->load();
    std::print(stdout, "baz(swap): foo.val={}, foo.lab={}\n", fuz->val,
               fuz->lab);
}

int main() {
    test_foo();
    test_bar();
    test_baz();
    return 0;
}