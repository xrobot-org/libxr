#pragma once

#include <tuple>
#include <type_traits>
#include <utility>

#include "../topic.hpp"
#include "libxr_def.hpp"

namespace LibXR
{
/// @brief 每次发布时直接执行函数的订阅句柄 / Subscription handle running a function on
/// publish
class Topic::Callback
{
  template <typename Function>
  struct FunctionTraits;

  template <typename Return, typename... Args>
  struct FunctionTraits<Return (*)(Args...)>
  {
    using ReturnType = Return;
    static constexpr size_t ARITY = sizeof...(Args);

    template <size_t Index>
    using Arg = std::tuple_element_t<Index, std::tuple<Args...>>;
  };

  template <typename T>
  struct MessageViewTraits
  {
    static constexpr bool VALUE = false;
  };

  template <typename Data>
  struct MessageViewTraits<MessageView<Data>>
  {
    static constexpr bool VALUE = true;
    using DataType = Data;
  };

  template <typename T>
  using RemoveCVRef = std::remove_cv_t<std::remove_reference_t<T>>;

  template <typename T>
  static constexpr bool IS_MESSAGE_VIEW = MessageViewTraits<RemoveCVRef<T>>::VALUE;

  template <typename T>
  static constexpr bool IS_RAW_DATA_VIEW = std::same_as<RemoveCVRef<T>, ConstRawData> ||
                                           std::same_as<RemoveCVRef<T>, RawMessageView>;

  template <typename T>
  static constexpr bool IS_RAW_DATA = std::same_as<RemoveCVRef<T>, RawData>;

  template <typename T>
  static constexpr bool IS_TYPED_DATA =
      !IS_MESSAGE_VIEW<T> && !IS_RAW_DATA_VIEW<T> && TopicPayload<RemoveCVRef<T>>;

  template <typename T>
  static constexpr bool IS_CALLBACK_PAYLOAD =
      IS_MESSAGE_VIEW<T> || IS_RAW_DATA_VIEW<T> || IS_TYPED_DATA<T>;

  template <typename T>
  static constexpr bool IS_MUTABLE_MESSAGE_VIEW_REF =
      IS_MESSAGE_VIEW<T> && std::is_lvalue_reference_v<T> &&
      !std::is_const_v<std::remove_reference_t<T>>;

  struct BlockHeader
  {
    using RunFun = void (*)(const BlockHeader*, bool, MicrosecondTimestamp, void*,
                            size_t);

    RunFun run = nullptr;
    TypeID::ID payload_type_id = nullptr;
    bool accepts_raw_payload = false;
  };

  template <typename PayloadArg>
  static TypeID::ID PayloadTypeID()
  {
    static_assert(!IS_MUTABLE_MESSAGE_VIEW_REF<PayloadArg>,
                  "LibXR::Topic::Callback does not accept MessageView<T>&; "
                  "use MessageView<T> or const MessageView<T>& instead.");
    static_assert(!IS_RAW_DATA<PayloadArg>,
                  "LibXR::Topic::Callback does not accept RawData as the payload; "
                  "use the topic's payload type T (keeps the type check), or "
                  "ConstRawData for raw bytes.");

    if constexpr (IS_RAW_DATA_VIEW<PayloadArg>)
    {
      return nullptr;
    }
    else if constexpr (IS_MESSAGE_VIEW<PayloadArg>)
    {
      using View = MessageViewTraits<RemoveCVRef<PayloadArg>>;
      return TypeID::GetID<typename View::DataType>();
    }
    else
    {
      static_assert(IS_TYPED_DATA<PayloadArg>,
                    "LibXR::Topic::Callback payload must be Topic::MessageView<T>, "
                    "Topic::RawMessageView, ConstRawData, T, T&, or const T&.");
      return TypeID::GetID<RemoveCVRef<PayloadArg>>();
    }
  }

  template <typename PayloadArg>
  static constexpr bool AcceptsRawPayload()
  {
    return IS_RAW_DATA_VIEW<PayloadArg>;
  }

  template <typename Function, typename BoundArg, typename PayloadArg, bool HasTimestamp>
  static void InvokePayload(
      Function fun, std::conditional_t<HasTimestamp, const BoundArg&, BoundArg&> arg,
      bool in_isr, MicrosecondTimestamp timestamp, void* payload_addr,
      size_t payload_size)
  {
    auto forward_call = [&](auto&& payload_arg)
    {
      if constexpr (HasTimestamp)
      {
        fun(in_isr, arg, timestamp, std::forward<decltype(payload_arg)>(payload_arg));
      }
      else
      {
        fun(in_isr, arg, std::forward<decltype(payload_arg)>(payload_arg));
      }
    };

    if constexpr (std::same_as<RemoveCVRef<PayloadArg>, ConstRawData>)
    {
      ConstRawData raw_payload{payload_addr, payload_size};
      forward_call(raw_payload);
    }
    else if constexpr (std::same_as<RemoveCVRef<PayloadArg>, RawMessageView>)
    {
      RawMessageView raw_message{timestamp, ConstRawData{payload_addr, payload_size}};
      forward_call(raw_message);
    }
    else if constexpr (IS_MESSAGE_VIEW<PayloadArg>)
    {
      using View = MessageViewTraits<RemoveCVRef<PayloadArg>>;
      using Data = typename View::DataType;
      forward_call(MessageView<Data>{timestamp, reinterpret_cast<Data*>(payload_addr)});
    }
    else
    {
      using Data = RemoveCVRef<PayloadArg>;
      forward_call(*reinterpret_cast<Data*>(payload_addr));
    }
  }

  template <typename Function, typename BoundArg, typename PayloadArg, bool HasTimestamp>
  struct InvocationBlock : public BlockHeader
  {
    InvocationBlock(Function fun, BoundArg&& arg)
        : BlockHeader{&Run, PayloadTypeID<PayloadArg>(), AcceptsRawPayload<PayloadArg>()},
          fun_(fun),
          arg_(std::move(arg))
    {
    }

    static void Run(const BlockHeader* header, bool in_isr,
                    MicrosecondTimestamp timestamp, void* payload_addr,
                    size_t payload_size)
    {
      auto* block = static_cast<const InvocationBlock*>(header);
      if constexpr (HasTimestamp)
      {
        InvokePayload<Function, BoundArg, PayloadArg, true>(
            block->fun_, block->arg_, in_isr, timestamp, payload_addr, payload_size);
      }
      else
      {
        InvokePayload<Function, BoundArg, PayloadArg, false>(
            block->fun_, const_cast<BoundArg&>(block->arg_), in_isr, timestamp,
            payload_addr, payload_size);
      }
    }

    Function fun_;
    BoundArg arg_;
  };

  template <typename Function, typename BoundArg, size_t Arity>
  struct Factory
  {
    static_assert(Arity == 3 || Arity == 4,
                  "LibXR::Topic::Callback function must be void(bool, Arg, Payload) "
                  "or void(bool, Arg, MicrosecondTimestamp, Payload).");
  };

  template <typename Function, typename BoundArg>
  struct Factory<Function, BoundArg, 3>
  {
    using Traits = FunctionTraits<Function>;
    using PayloadArg = typename Traits::template Arg<2>;

    static BlockHeader* Create(Function fun, BoundArg&& arg)
    {
      static_assert(std::same_as<typename Traits::ReturnType, void>);
      static_assert(std::same_as<typename Traits::template Arg<0>, bool>);
      static_assert(std::same_as<typename Traits::template Arg<1>, BoundArg>);
      static_assert(IS_CALLBACK_PAYLOAD<PayloadArg>);
      return new InvocationBlock<Function, BoundArg, PayloadArg, false>(fun,
                                                                        std::move(arg));
    }
  };

  template <typename Function, typename BoundArg>
  struct Factory<Function, BoundArg, 4>
  {
    using Traits = FunctionTraits<Function>;
    using TimestampArg = typename Traits::template Arg<2>;
    using PayloadArg = typename Traits::template Arg<3>;

    static BlockHeader* Create(Function fun, BoundArg&& arg)
    {
      static_assert(std::same_as<typename Traits::ReturnType, void>);
      static_assert(std::same_as<typename Traits::template Arg<0>, bool>);
      static_assert(std::same_as<typename Traits::template Arg<1>, BoundArg>);
      static_assert(std::same_as<RemoveCVRef<TimestampArg>, MicrosecondTimestamp>);
      static_assert(IS_CALLBACK_PAYLOAD<PayloadArg>);
      return new InvocationBlock<Function, BoundArg, PayloadArg, true>(fun,
                                                                       std::move(arg));
    }
  };

  static void EmptyRun(const BlockHeader* header, bool in_isr,
                       MicrosecondTimestamp timestamp, void* payload_addr,
                       size_t payload_size)
  {
    UNUSED(header);
    UNUSED(in_isr);
    UNUSED(timestamp);
    UNUSED(payload_addr);
    UNUSED(payload_size);
  }

  inline static BlockHeader empty_block_{&EmptyRun, nullptr, false};

 public:
  /// @brief 构造空回调句柄 / Construct empty callback handle
  Callback() = default;

  /// @brief 拷贝构造（共享同一底层回调块） / Copy-construct (shares underlying block)
  Callback(const Callback& other) = default;

  /// @brief 拷贝赋值（共享同一底层回调块） / Copy-assign (shares underlying block)
  Callback& operator=(const Callback& other) = default;

  /**
   * @brief 创建回调订阅句柄（`arg` 拷贝存入新分配的回调块） / Create callback handle
   *        (`arg` is copied into newly allocated block)
   */
  template <typename BoundArg, typename Callable>
  [[nodiscard]] static Callback Create(Callable fun, BoundArg arg)
  {
    using Function = decltype(+std::declval<Callable>());
    using Traits = FunctionTraits<Function>;
    static_assert(Traits::ARITY == 3 || Traits::ARITY == 4,
                  "LibXR::Topic::Callback::Create expects a capture-free callable "
                  "with bool and bound-argument parameters.");
    return Callback(
        Factory<Function, BoundArg, Traits::ARITY>::Create(+fun, std::move(arg)));
  }

  /// @brief 执行回调 / Run callback
  void Run(bool in_isr, MicrosecondTimestamp timestamp, void* payload_addr,
           size_t payload_size) const
  {
    block_->run(block_, in_isr, timestamp, payload_addr, payload_size);
  }

  /// @brief 读取期望的 payload 类型标识 / Get expected payload type ID
  TypeID::ID PayloadTypeID() const { return block_->payload_type_id; }

  /// @brief 是否按 raw payload 视图接收 / Whether receiving as raw payload view
  bool IsRawPayloadView() const { return block_->accepts_raw_payload; }

 private:
  explicit Callback(BlockHeader* block) : block_(block ? block : &empty_block_) {}

  BlockHeader* block_ = &empty_block_;
};

/// @brief 挂在 topic 订阅链表里的回调记录 / Callback record in topic subscriber list
struct Topic::CallbackBlock : public Topic::SuberBlock
{
  /// @brief 构造回调订阅块 / Construct callback subscriber block
  explicit CallbackBlock(const Callback& callback) noexcept
      : SuberBlock(SuberType::CALLBACK), cb(callback)
  {
  }

  /// @brief 按 topic 固定 payload 大小执行回调 / Run callback with topic payload size
  void Run(bool in_isr, MicrosecondTimestamp timestamp, void* payload_addr,
           size_t payload_size) const
  {
    cb.Run(in_isr, timestamp, payload_addr, payload_size);
  }

  Callback cb;  ///< 订阅回调句柄 / Subscribed callback handle
};

/**
 * @brief 注册回调订阅者（初始化期动态分配，在发布锁内运行，不可重入发布同主题） /
 *        Register callback subscriber (init-time allocation; runs under publish lock,
 *        do not re-enter same topic; type mismatch is fatal in all builds)
 */
inline void Topic::RegisterCallback(Callback& cb)
{
  if (!cb.IsRawPayloadView())
  {
    RequireCallbackType(block_, cb.PayloadTypeID());
  }

  auto* node = new CallbackBlock(cb);
  block_->subers.Add(*node);
}
}  // namespace LibXR
