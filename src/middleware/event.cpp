#include "event.hpp"

using namespace LibXR;

template class LibXR::Callback<uint32_t>;

namespace
{
struct EventEntry : public LockFreeList::BaseNode
{
  explicit EventEntry(uint32_t id) noexcept : event(id) {}

  uint32_t event = 0;
  LockFreeList callbacks{};
};
}  // namespace

void Event::Register(uint32_t event, const Callback& cb)
{
  CallbackList list = GetList(event);
  auto* node = new LockFreeList::Node<Callback>(cb);
  list->Add(*node);
}

void Event::Active(uint32_t event)
{
  auto* entry = events_.Find<EventEntry>([event](const EventEntry& node)
                                         { return node.event == event; });
  if (entry == nullptr)
  {
    return;
  }

  ActiveFromCallback(&entry->callbacks, event, false);
}

void Event::ActiveFromCallback(CallbackList list, uint32_t event, bool in_isr)
{
  if (list == nullptr)
  {
    return;
  }

  list->Foreach<Callback>(
      [in_isr, event](Callback& cb)
      {
        cb.Run(in_isr, event);
        return ErrorCode::OK;
      });
}

Event::CallbackList Event::GetList(uint32_t event)
{
  auto* entry = events_.FindOrAdd<EventEntry>([event](const EventEntry& node)
                                              { return node.event == event; }, [event]()
                                              { return new EventEntry(event); });
  return &entry->callbacks;
}

void Event::Bind(Event& sources, uint32_t source_event, uint32_t target_event)
{
  struct BindBlock
  {
    Event* target;
    Event::CallbackList list;
    uint32_t event;
  };

  auto* block = new BindBlock{this, GetList(target_event), target_event};

  auto bind_fun = [](bool in_isr, BindBlock* target_block, uint32_t event)
  {
    UNUSED(event);
    target_block->target->ActiveFromCallback(target_block->list, target_block->event,
                                             in_isr);
  };

  auto cb = Callback::Create(bind_fun, block);

  sources.Register(source_event, cb);
}
