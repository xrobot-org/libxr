/**
 * @file
 * @brief 终端线程与轮询入口 / Thread and polling entry points for Terminal.
 */

/**
 * @brief 在线程中读取输入并驱动终端 / Read input and drive the terminal in a thread.
 * @param term 终端实例 / Terminal instance.
 * @note 无数据时通过零长度 BLOCK 读等待队列非空；取得输入后，在 write_mutex_ 保护下
 *       解析并提交输出。
 *       With no data, a zero-length BLOCK read waits for a nonempty queue. Received
 *       input is parsed and output committed under write_mutex_.
 */
static void ThreadFun(Terminal* term)
{
  Semaphore read_sem, write_sem;
  ReadOperation op(read_sem);

  term->write_op_ = WriteOperation(write_sem, 10);

  while (true)
  {
    term->request_read_size_ = LibXR::min(term->read_port_->Size(), READ_BUFF_SIZE);
    auto buffer = RawData(term->read_buff_, term->request_read_size_);

    if ((*term->read_port_)(buffer, op) == ErrorCode::OK && term->request_read_size_ > 0)
    {
      term->write_mutex_->Lock();
      term->Parse(buffer);
      (void)term->write_stream_.Commit();
      term->write_mutex_->Unlock();
    }
  }
}

/**
 * @brief 检查读取结果并推进终端输入 / Check read completion and advance terminal input.
 * @param term 终端实例 / Terminal instance.
 * @note 每轮最多解析一批。提交失败或读取出错时，下轮重试；等待期间不重复提交。
 *       Parse at most one batch per tick. Retry rejected or failed reads on the next
 *       tick and leave pending reads alone.
 */
static void TaskFun(Terminal* term)
{
  using Status = ReadOperation::OperationPollingStatus;
  auto start_read = [term]()
  {
    term->request_read_size_ =
        LibXR::min(LibXR::max(1u, term->read_port_->Size()), READ_BUFF_SIZE);
    ReadOperation op(term->read_status_);
    return (*term->read_port_)(RawData(term->read_buff_, term->request_read_size_), op);
  };

  auto status = term->read_status_.load(std::memory_order_acquire);
  if (status == Status::READY)
  {
    if (start_read() != ErrorCode::OK)
    {
      return;
    }
    status = term->read_status_.load(std::memory_order_acquire);
  }
  if (status == Status::ERROR)
  {
    term->read_status_.store(Status::READY, std::memory_order_release);
    return;
  }
  if (status != Status::DONE)
  {
    return;
  }

  term->write_mutex_->Lock();
  RawData buffer(term->read_buff_, term->request_read_size_);
  term->Parse(buffer);
  (void)term->write_stream_.Commit();
  term->write_mutex_->Unlock();

  // A rejected submission leaves the polling status untouched.
  term->read_status_.store(Status::READY, std::memory_order_release);
  (void)start_read();
}
